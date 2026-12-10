#include <gtest/gtest.h>

#include "fake_autopilot.hpp"
#include "rs/vehicle/command_service.hpp"

namespace rs::vehicle {
using namespace std::chrono_literals;
using test::FakeArduCopter;
using test::FakePipeline;

class CommandServiceTest : public ::testing::Test {
 protected:
  CommandServiceTest() {
    vc.callsign = "D1";
    vc.id = {11};
    svc = std::make_unique<CommandService>(pipe, sched, vc, pol, 255, 190, std::make_shared<NullLogger>(), bus);
  }
  CommandRequest req(uint16_t cmd, Priority pr = Priority::kMission) {
    CommandRequest r;
    r.command = cmd;
    r.ctx.priority = pr;
    r.ctx.actor = "test";
    return r;
  }
  std::vector<CommandOutcome> outs;
  CommandCallback rec() {
    return [this](const CommandOutcome& o) { outs.push_back(o); };
  }

  ManualScheduler sched;
  FakePipeline pipe{sched};
  FakeArduCopter ap{pipe, 11};
  VehicleConfig vc;
  CommandPolicy pol;
  EventBus bus{std::make_shared<NullLogger>(), 1000};
  std::unique_ptr<CommandService> svc;
};

TEST_F(CommandServiceTest, AcceptedCommandSucceedsAndEmitsEvents) {
  svc->submit(req(MAV_CMD_DO_SET_SERVO), rec());
  sched.advance(100ms);
  ASSERT_EQ(outs.size(), 1u);
  EXPECT_TRUE(outs[0].status);
  EXPECT_EQ(outs[0].attempts, 1);
  int submitted = 0, results = 0;
  for (const auto& e : bus.last(100)) {
    submitted += e.type == "CommandSubmitted";
    results += e.type == "CommandResult" && e.actor == "test";
  }
  EXPECT_EQ(submitted, 1);
  EXPECT_EQ(results, 1);
}

TEST_F(CommandServiceTest, LostAcksAreRetriedWithConfirmationIncrement) {
  ap.drop_acks = 2;
  svc->submit(req(MAV_CMD_DO_SET_SERVO), rec());
  sched.advance(10s);
  ASSERT_EQ(outs.size(), 1u);
  EXPECT_TRUE(outs[0].status);
  EXPECT_EQ(outs[0].attempts, 3);
  const auto sent = pipe.sent_of(MAVLINK_MSG_ID_COMMAND_LONG);
  ASSERT_EQ(sent.size(), 3u);
  EXPECT_EQ(mavlink_msg_command_long_get_confirmation(&sent[2]), 2);
}

TEST_F(CommandServiceTest, TimesOutAfterMaxRetries) {
  ap.drop_acks = 100;
  svc->submit(req(MAV_CMD_DO_SET_SERVO), rec());
  sched.advance(30s);
  ASSERT_EQ(outs.size(), 1u);
  ASSERT_FALSE(outs[0].status);
  EXPECT_EQ(outs[0].status.error().code, ErrorCode::kTimeout);
  EXPECT_EQ(outs[0].attempts, pol.max_retries + 1);
}

TEST_F(CommandServiceTest, DeniedAndUnsupportedMapToErrorCodes) {
  ap.scripted[MAV_CMD_DO_SET_SERVO] = {MAV_RESULT_DENIED};
  ap.scripted[MAV_CMD_DO_SET_RELAY] = {MAV_RESULT_UNSUPPORTED};
  svc->submit(req(MAV_CMD_DO_SET_SERVO), rec());
  svc->submit(req(MAV_CMD_DO_SET_RELAY), rec());
  sched.advance(1s);
  ASSERT_EQ(outs.size(), 2u);
  EXPECT_EQ(outs[0].status.error().code, ErrorCode::kDenied);
  EXPECT_EQ(outs[1].status.error().code, ErrorCode::kNotImplemented);
}

TEST_F(CommandServiceTest, TemporarilyRejectedBacksOffThenSucceeds) {
  ap.scripted[MAV_CMD_DO_SET_SERVO] = {MAV_RESULT_TEMPORARILY_REJECTED, MAV_RESULT_ACCEPTED};
  svc->submit(req(MAV_CMD_DO_SET_SERVO), rec());
  sched.advance(300ms);
  EXPECT_TRUE(outs.empty());  // still backing off
  sched.advance(1s);
  ASSERT_EQ(outs.size(), 1u);
  EXPECT_TRUE(outs[0].status);
  EXPECT_EQ(outs[0].attempts, 2);
}

TEST_F(CommandServiceTest, InProgressWaitsForFinalResult) {
  ap.scripted[MAV_CMD_DO_SET_SERVO] = {MAV_RESULT_IN_PROGRESS};
  svc->submit(req(MAV_CMD_DO_SET_SERVO), rec());
  sched.advance(3s);  // longer than one ack timeout: no retry, still waiting
  EXPECT_TRUE(outs.empty());
  EXPECT_EQ(pipe.sent_of(MAVLINK_MSG_ID_COMMAND_LONG).size(), 1u);
  ap.ack(MAV_CMD_DO_SET_SERVO, MAV_RESULT_ACCEPTED);
  sched.advance(100ms);
  ASSERT_EQ(outs.size(), 1u);
  EXPECT_TRUE(outs[0].status);
}

TEST_F(CommandServiceTest, OneInFlightAndPriorityOrder) {
  ap.ack_latency = 200ms;
  svc->submit(req(MAV_CMD_DO_SET_SERVO, Priority::kMission), rec());  // goes in flight at once
  svc->submit(req(MAV_CMD_DO_SET_RELAY, Priority::kDev), rec());
  svc->submit(req(MAV_CMD_DO_CHANGE_SPEED, Priority::kMission), rec());
  EXPECT_EQ(pipe.commands_sent().size(), 1u);
  EXPECT_EQ(svc->queued(), 2u);
  sched.advance(2s);
  const auto sent = pipe.commands_sent();
  ASSERT_EQ(sent.size(), 3u);
  EXPECT_EQ(sent[1], MAV_CMD_DO_CHANGE_SPEED);  // mission before dev
  EXPECT_EQ(sent[2], MAV_CMD_DO_SET_RELAY);
}

TEST_F(CommandServiceTest, SafetyPreemptsAndCancelsNonSafetyWork) {
  ap.ack_latency = 200ms;
  svc->submit(req(MAV_CMD_NAV_TAKEOFF), rec());
  svc->submit(req(MAV_CMD_DO_SET_SERVO), rec());
  svc->submit(req(MAV_CMD_DO_SET_MODE, Priority::kSafety), rec());
  ASSERT_EQ(outs.size(), 2u);
  EXPECT_EQ(outs[0].command, MAV_CMD_NAV_TAKEOFF);
  EXPECT_EQ(outs[0].status.error().code, ErrorCode::kCancelled);
  EXPECT_EQ(outs[1].status.error().code, ErrorCode::kCancelled);
  sched.advance(1s);
  ASSERT_EQ(outs.size(), 3u);
  EXPECT_EQ(outs[2].command, MAV_CMD_DO_SET_MODE);
  EXPECT_TRUE(outs[2].status);
}

TEST_F(CommandServiceTest, StaleAckForPreemptedCommandIsIgnored) {
  ap.ack_latency = 200ms;
  svc->submit(req(MAV_CMD_NAV_TAKEOFF), rec());
  svc->submit(req(MAV_CMD_DO_SET_MODE, Priority::kSafety), rec());
  sched.advance(1s);  // the takeoff ACK arrives while DO_SET_MODE is in flight: must not complete it
  ASSERT_EQ(outs.size(), 2u);
  EXPECT_EQ(outs[1].command, MAV_CMD_DO_SET_MODE);
  EXPECT_TRUE(outs[1].status);
}

TEST_F(CommandServiceTest, QueueLimitAndCancelAll) {
  pol.queue_limit = 2;
  ap.drop_acks = 100;
  for (int i = 0; i < 4; ++i) svc->submit(req(MAV_CMD_DO_SET_SERVO), rec());
  ASSERT_EQ(outs.size(), 1u);  // 1 in flight, 2 queued, 1 rejected
  EXPECT_EQ(outs[0].status.error().code, ErrorCode::kQueueFull);
  svc->cancel_all("vehicle lost");
  ASSERT_EQ(outs.size(), 4u);
  for (size_t i = 1; i < 4; ++i) EXPECT_EQ(outs[i].status.error().code, ErrorCode::kCancelled);
  EXPECT_FALSE(svc->busy());
}

TEST_F(CommandServiceTest, SendFailureIsRetriedNotLost) {
  pipe.fail_sends = true;
  svc->submit(req(MAV_CMD_DO_SET_SERVO), rec());
  sched.advance(1400ms);  // first attempt failed to send; retry due at the 1.5 s ack timeout
  pipe.fail_sends = false;
  sched.advance(3s);
  ASSERT_EQ(outs.size(), 1u);
  EXPECT_TRUE(outs[0].status);
  EXPECT_EQ(outs[0].attempts, 2);
}

TEST_F(CommandServiceTest, AckForOtherGcsIsIgnored) {
  ap.drop_acks = 1;
  svc->submit(req(MAV_CMD_DO_SET_SERVO), rec());
  mavlink_message_t m;
  mavlink_msg_command_ack_pack(11, 1, &m, MAV_CMD_DO_SET_SERVO, MAV_RESULT_DENIED, 0, 0, 254, 190);
  pipe.deliver(m);
  EXPECT_TRUE(outs.empty());
}

}  // namespace rs::vehicle
