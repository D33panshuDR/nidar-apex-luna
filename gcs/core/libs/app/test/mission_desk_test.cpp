#include <gtest/gtest.h>

#include <algorithm>

#include "fake_autopilot.hpp"
#include "fake_vehicle.hpp"
#include "rs/app/mission_desk.hpp"

namespace rs::app {
using test::FakeVehicle;
using vehicle::test::FakePipeline;
using namespace std::chrono_literals;

class MissionDeskTest : public ::testing::Test {
 protected:
  MissionDeskTest() {
    fence.max_alt_m = 60;
    fence.polygon.vertices = {{-35.361462, 149.163037}, {-35.361462, 149.167437},
                              {-35.365062, 149.167437}, {-35.365062, 149.163037}};
    auto d = std::make_unique<FakeVehicle>("D1", 11);
    d->cfg.band_m = 14;
    reg.add(std::make_unique<FakeVehicle>("S1", 1, VehicleRole::kScout));
    reg.add(std::move(d));
    bus.add_listener([this](const Event& e) { events.push_back(e); });
    desk = std::make_unique<MissionDesk>(pipe, sched, reg, fence, 3.0, 255, 190, std::make_shared<NullLogger>(), bus);
  }

  mavlink_message_t report(uint32_t seq, uint16_t track = 4) {
    mavlink_message_t m;
    mavlink_msg_rs_target_report_pack(1, 191, &m, 1'700'000'000'000'000ULL, -353632000, 1491652000, seq, 150, 80, 1, 0,
                                      track, 3);
    return m;
  }
  mavlink_message_t status(uint32_t task, uint8_t phase, uint8_t reason = 0, uint8_t sysid = 11) {
    mavlink_message_t m;
    mavlink_msg_rs_delivery_status_pack(sysid, 191, &m, task, phase, 1, reason);
    return m;
  }
  DispatchRequest req() const { return {"D1", 7, -35.3632, 149.1652, 5.0f, 300, "op"}; }
  std::vector<std::string> types() const {
    std::vector<std::string> r;
    for (const auto& e : events) r.push_back(e.type);
    return r;
  }

  GeofencePolicy fence;
  ManualScheduler sched;
  FakePipeline pipe{sched};
  fleet::FleetRegistry reg;
  EventBus bus{std::make_shared<NullLogger>(), 1000};
  std::vector<Event> events;
  std::unique_ptr<MissionDesk> desk;
};

TEST_F(MissionDeskTest, TargetReportIsAcknowledgedAndPublished) {
  pipe.deliver(report(9));

  const auto acks = pipe.sent_of(MAVLINK_MSG_ID_RS_TARGET_ACK);
  ASSERT_EQ(acks.size(), 1u);
  EXPECT_EQ(mavlink_msg_rs_target_ack_get_report_seq(&acks[0]), 9u);
  EXPECT_EQ(mavlink_msg_rs_target_ack_get_target_system(&acks[0]), 1);
  EXPECT_EQ(types(), std::vector<std::string>{"TargetReported"});
  EXPECT_EQ(events[0].vehicle, "S1");
  EXPECT_EQ(events[0].details["track_id"], 4);
  EXPECT_EQ(desk->reports().size(), 1u);
}

TEST_F(MissionDeskTest, ResentReportIsAcknowledgedAgainButPublishedOnce) {
  pipe.deliver(report(9));

  pipe.deliver(report(9));

  EXPECT_EQ(pipe.sent_of(MAVLINK_MSG_ID_RS_TARGET_ACK).size(), 2u);
  EXPECT_EQ(types().size(), 1u);
}

TEST_F(MissionDeskTest, DispatchSendsTaskAtTheVehiclesBand) {
  auto id = desk->dispatch(req());

  ASSERT_TRUE(id);
  const auto sent = pipe.sent_of(MAVLINK_MSG_ID_RS_DELIVERY_TASK);
  ASSERT_EQ(sent.size(), 1u);
  mavlink_rs_delivery_task_t t;
  mavlink_msg_rs_delivery_task_decode(&sent[0], &t);
  EXPECT_EQ(t.task_id, *id);
  EXPECT_EQ(t.target_system, 11);
  EXPECT_EQ(t.target_id, 7);
  EXPECT_EQ(t.drop_alt_dm, 50);
  EXPECT_EQ(t.cruise_alt_dm, 140);
  EXPECT_EQ(t.action, 0);
  EXPECT_EQ(types(), std::vector<std::string>{"DeliveryDispatched"});
  EXPECT_EQ(events[0].correlation_id, "task-" + std::to_string(*id));
}

TEST_F(MissionDeskTest, DispatchToScoutIsRejected) {
  auto r = req();
  r.vehicle = "S1";

  EXPECT_EQ(desk->dispatch(r).error().code, ErrorCode::kInvalidArgument);
}

TEST_F(MissionDeskTest, DispatchToUnknownVehicleIsRejected) {
  auto r = req();
  r.vehicle = "D9";

  EXPECT_EQ(desk->dispatch(r).error().code, ErrorCode::kNotFound);
}

TEST_F(MissionDeskTest, DispatchOutsideFenceIsRejected) {
  auto r = req();
  r.lat = -35.30;

  EXPECT_EQ(desk->dispatch(r).error().code, ErrorCode::kOutsideFence);
  EXPECT_TRUE(pipe.sent.empty());
}

TEST_F(MissionDeskTest, SecondTaskWhileBusyIsRejectedUntilTheFirstIsDone) {
  auto first = desk->dispatch(req());
  ASSERT_TRUE(first);

  EXPECT_EQ(desk->dispatch(req()).error().code, ErrorCode::kConflict);
  pipe.deliver(status(*first, 10));
  EXPECT_TRUE(desk->dispatch(req()));
}

TEST_F(MissionDeskTest, StatusUpdatesPhaseOncePerChange) {
  auto id = *desk->dispatch(req());

  pipe.deliver(status(id, 3));
  pipe.deliver(status(id, 3));
  pipe.deliver(status(id, 11, 6));

  const auto& t = desk->tasks().at(id);
  EXPECT_EQ(t.phase, DeliveryPhase::kAborted);
  EXPECT_EQ(t.reason, "OPERATOR_ABORT");
  EXPECT_EQ(types(), (std::vector<std::string>{"DeliveryDispatched", "DeliveryPhase", "DeliveryPhase"}));
  EXPECT_EQ(events.back().severity, Severity::kWarn);
}

TEST_F(MissionDeskTest, StatusFromAnotherDroneIsIgnored) {
  auto id = *desk->dispatch(req());

  pipe.deliver(status(id, 3, 0, 12));

  EXPECT_EQ(desk->tasks().at(id).phase, DeliveryPhase::kPending);
}

TEST_F(MissionDeskTest, UnansweredTaskIsResentThenGivenUp) {
  auto id = *desk->dispatch(req());

  sched.advance(15s);

  EXPECT_EQ(pipe.sent_of(MAVLINK_MSG_ID_RS_DELIVERY_TASK).size(), static_cast<size_t>(MissionDesk::kMaxSendAttempts));
  EXPECT_EQ(desk->tasks().at(id).phase, DeliveryPhase::kUnanswered);
  EXPECT_EQ(types().back(), "DeliveryUnanswered");
  EXPECT_TRUE(desk->dispatch(req()));  // the drone is free again
}

TEST_F(MissionDeskTest, AnsweredTaskIsNotResent) {
  auto id = *desk->dispatch(req());
  pipe.deliver(status(id, 1));

  sched.advance(5s);

  EXPECT_EQ(pipe.sent_of(MAVLINK_MSG_ID_RS_DELIVERY_TASK).size(), 1u);
}

TEST_F(MissionDeskTest, AbortIsResentUntilTheDroneConfirms) {
  auto id = *desk->dispatch(req());
  pipe.deliver(status(id, 3));

  ASSERT_TRUE(desk->abort(id, "op"));
  sched.advance(2500ms);
  pipe.deliver(status(id, 11, 6));
  sched.advance(3s);

  const auto sent = pipe.sent_of(MAVLINK_MSG_ID_RS_DELIVERY_TASK);
  ASSERT_EQ(sent.size(), 4u);  // start + abort + 2 re-sends
  EXPECT_EQ(mavlink_msg_rs_delivery_task_get_action(&sent.back()), 1);
}

TEST_F(MissionDeskTest, AbortOfFinishedTaskFails) {
  auto id = *desk->dispatch(req());
  pipe.deliver(status(id, 10));

  EXPECT_EQ(desk->abort(id, "op").error().code, ErrorCode::kConflict);
  EXPECT_EQ(desk->abort(999, "op").error().code, ErrorCode::kNotFound);
}

TEST_F(MissionDeskTest, UpsertTargetPublishesOnStatusChangeOnly) {
  TargetRow t{3, -35.3632, 149.1652, 1.2f, "CANDIDATE", 2, 0.6f, "", 0, 0};

  ASSERT_TRUE(desk->upsert_target(t, "rs_mission"));
  t.n_obs = 3;
  ASSERT_TRUE(desk->upsert_target(t, "rs_mission"));
  t.status = "CONFIRMED";
  ASSERT_TRUE(desk->upsert_target(t, "rs_mission"));

  EXPECT_EQ(types(), (std::vector<std::string>{"TargetUpdated", "TargetUpdated"}));
  EXPECT_EQ(desk->targets().at(3).n_obs, 3u);
}

TEST_F(MissionDeskTest, UpsertTargetRejectsIdZero) {
  EXPECT_EQ(desk->upsert_target({}, "x").error().code, ErrorCode::kInvalidArgument);
}

TEST_F(MissionDeskTest, ModuleStatusIsStoredAndHealthChangesPublished) {
  mavlink_message_t m;
  mavlink_msg_rs_module_status_pack(11, 191, &m, 5, 100, 2, 0x0b, 0);

  pipe.deliver(m);
  pipe.deliver(m);

  ASSERT_TRUE(desk->module(11));
  EXPECT_EQ(desk->module(11)->health, 0x0b);
  EXPECT_EQ(types(), std::vector<std::string>{"ModuleHealth"});
}

}  // namespace rs::app

namespace rs::app {

TEST_F(MissionDeskTest, DispatchToAVehicleFlyingARouteIsAConflict) {
  desk->set_route_check([](uint8_t sysid) -> std::optional<uint32_t> { return sysid == 11 ? std::optional<uint32_t>{4} : std::nullopt; });

  auto id = desk->dispatch(req());

  ASSERT_FALSE(id);
  EXPECT_EQ(id.error().code, ErrorCode::kConflict);
  EXPECT_TRUE(pipe.sent_of(MAVLINK_MSG_ID_RS_DELIVERY_TASK).empty());
}

TEST_F(MissionDeskTest, DispatchIsRefusedWhileTheDroneStandsOutsideTheGeofence) {
  static_cast<FakeVehicle*>(reg.find("D1"))->t.lat_deg = 23.2917;

  auto r = desk->dispatch(req());

  ASSERT_FALSE(r);
  EXPECT_EQ(r.error().code, ErrorCode::kOutsideFence);
  EXPECT_TRUE(pipe.sent.empty());
}

// ---- survey pipeline command (RS_MODULE_COMMAND) -------------------------------------------------------------

namespace {
mavlink_message_t survey_status(uint8_t sysid, uint8_t state, uint8_t health = 0x03) {
  mavlink_message_t m;
  mavlink_msg_rs_module_status_pack(sysid, 191, &m, 120, 100, 1 /*survey*/, health, state);
  return m;
}
}  // namespace

TEST_F(MissionDeskTest, SurveyStartIsSentAtOnceToTheScout) {
  ASSERT_TRUE(desk->set_survey("S1", true, "op"));

  const auto sent = pipe.sent_of(MAVLINK_MSG_ID_RS_MODULE_COMMAND);
  ASSERT_EQ(sent.size(), 1u);
  mavlink_rs_module_command_t c;
  mavlink_msg_rs_module_command_decode(&sent[0], &c);
  EXPECT_EQ(c.target_system, 1);
  EXPECT_EQ(c.module, 1);
  EXPECT_EQ(c.enable, 1);
  EXPECT_EQ(types(), std::vector<std::string>{"SurveyCommand"});
  EXPECT_EQ(events[0].vehicle, "S1");
}

TEST_F(MissionDeskTest, SurveyCommandToADeliveryDroneOrAnUnknownOneIsRejected) {
  EXPECT_EQ(desk->set_survey("D1", true, "op").error().code, ErrorCode::kInvalidArgument);
  EXPECT_EQ(desk->set_survey("S9", true, "op").error().code, ErrorCode::kNotFound);
  EXPECT_TRUE(pipe.sent_of(MAVLINK_MSG_ID_RS_MODULE_COMMAND).empty());
}

TEST_F(MissionDeskTest, UnconfirmedSurveyCommandIsResentEverySecondAndNeverGivenUp) {
  ASSERT_TRUE(desk->set_survey("S1", true, "op"));

  sched.advance(10min);  // the drone is unreachable for ten minutes

  EXPECT_GE(pipe.sent_of(MAVLINK_MSG_ID_RS_MODULE_COMMAND).size(), 600u);
  const auto w = desk->module_want(1);
  ASSERT_TRUE(w);
  EXPECT_FALSE(w->confirmed);
  EXPECT_TRUE(w->enable);
}

TEST_F(MissionDeskTest, SurveyCommandLandsWhenTheDroneIsReachableAgain) {
  ASSERT_TRUE(desk->set_survey("S1", true, "op"));
  sched.advance(90s);                                // network down: only retries
  const size_t before = pipe.sent_of(MAVLINK_MSG_ID_RS_MODULE_COMMAND).size();

  pipe.deliver(survey_status(1, 0b00));              // the drone is back, still off: not confirmed
  EXPECT_FALSE(desk->module_want(1)->confirmed);
  pipe.deliver(survey_status(1, 0b11));              // it applied the command: on and running

  EXPECT_TRUE(desk->module_want(1)->confirmed);
  sched.advance(30s);
  EXPECT_EQ(pipe.sent_of(MAVLINK_MSG_ID_RS_MODULE_COMMAND).size(), before);  // confirmed: nothing more is sent
  const auto t = types();
  EXPECT_EQ(std::count(t.begin(), t.end(), "SurveyPipeline"), 1);  // exactly one confirmation event
}

TEST_F(MissionDeskTest, ConfirmedSurveyStateIsNotReassertedAfterTheDroneRebooted) {
  ASSERT_TRUE(desk->set_survey("S1", true, "op"));
  pipe.deliver(survey_status(1, 0b11));
  const size_t sent = pipe.sent_of(MAVLINK_MSG_ID_RS_MODULE_COMMAND).size();
  events.clear();

  pipe.deliver(survey_status(1, 0b00));              // the Jetson rebooted: back to the starting state
  sched.advance(20s);

  EXPECT_EQ(pipe.sent_of(MAVLINK_MSG_ID_RS_MODULE_COMMAND).size(), sent);
  ASSERT_FALSE(events.empty());
  EXPECT_EQ(events.back().type, "SurveyPipeline");
  EXPECT_EQ(events.back().severity, Severity::kWarn);
}

TEST_F(MissionDeskTest, NewerSurveyCommandReplacesAnUnconfirmedOlderOne) {
  ASSERT_TRUE(desk->set_survey("S1", true, "op"));
  ASSERT_TRUE(desk->set_survey("S1", false, "op"));
  pipe.sent.clear();

  sched.advance(2s);

  const auto sent = pipe.sent_of(MAVLINK_MSG_ID_RS_MODULE_COMMAND);
  ASSERT_FALSE(sent.empty());
  mavlink_rs_module_command_t c;
  mavlink_msg_rs_module_command_decode(&sent.back(), &c);  // decode zero-fills what MAVLink 2 trimmed off the wire
  EXPECT_EQ(c.enable, 0);
  EXPECT_FALSE(desk->module_want(1)->enable);
}

TEST_F(MissionDeskTest, ForgettingAVehicleDropsItsPendingSurveyCommand) {
  ASSERT_TRUE(desk->set_survey("S1", true, "op"));

  desk->forget(1);
  pipe.sent.clear();
  sched.advance(5s);

  EXPECT_TRUE(pipe.sent_of(MAVLINK_MSG_ID_RS_MODULE_COMMAND).empty());
  EXPECT_FALSE(desk->module_want(1));
}

}  // namespace rs::app
