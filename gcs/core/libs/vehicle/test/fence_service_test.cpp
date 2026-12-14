#include <gtest/gtest.h>

#include "fake_autopilot.hpp"
#include "rs/vehicle/fence_service.hpp"

namespace rs::vehicle {
using namespace std::chrono_literals;
using test::FakePipeline;

class FenceServiceTest : public ::testing::Test {
 protected:
  void request(uint16_t seq) {
    mavlink_message_t m;
    mavlink_msg_mission_request_pack(11, 1, &m, 255, 190, seq, MAV_MISSION_TYPE_FENCE);
    pipe.deliver(m);
  }
  void ack(uint8_t type, uint8_t mission = MAV_MISSION_TYPE_FENCE) {
    mavlink_message_t m;
    mavlink_msg_mission_ack_pack(11, 1, &m, 255, 190, type, mission);
    pipe.deliver(m);
  }
  void upload() {
    svc.upload(square, [this](Status s) { results.push_back(std::move(s)); });
  }

  ManualScheduler sched;
  FakePipeline pipe{sched};
  VehicleConfig vc{.callsign = "D1", .id = {11}};
  CommandPolicy pol;
  geo::Polygon square{{{23.1, 77.1}, {23.1, 77.2}, {23.2, 77.2}, {23.2, 77.1}}};
  FenceService svc{pipe, sched, vc, pol, 255, 190, std::make_shared<NullLogger>()};
  std::vector<Status> results;
};

TEST_F(FenceServiceTest, SendsEachRequestedCornerAndEndsOnTheAck) {
  upload();
  ASSERT_EQ(pipe.sent_of(MAVLINK_MSG_ID_MISSION_COUNT).size(), 1u);
  EXPECT_EQ(mavlink_msg_mission_count_get_count(&pipe.sent[0]), 4);

  for (uint16_t i = 0; i < 4; ++i) request(i);
  ack(MAV_MISSION_ACCEPTED);

  const auto items = pipe.sent_of(MAVLINK_MSG_ID_MISSION_ITEM_INT);
  ASSERT_EQ(items.size(), 4u);
  EXPECT_EQ(mavlink_msg_mission_item_int_get_command(&items[2]), MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION);
  EXPECT_EQ(mavlink_msg_mission_item_int_get_param1(&items[2]), 4.f);
  EXPECT_EQ(mavlink_msg_mission_item_int_get_x(&items[2]), 232000000);
  EXPECT_EQ(mavlink_msg_mission_item_int_get_y(&items[2]), 772000000);
  ASSERT_EQ(results.size(), 1u);
  EXPECT_TRUE(results[0]);
}

TEST_F(FenceServiceTest, IgnoresAnAckThatDoesNotEndThisUpload) {
  upload();
  request(0);

  ack(MAV_MISSION_ACCEPTED);                            // only one of four corners sent
  ack(MAV_MISSION_ERROR, MAV_MISSION_TYPE_MISSION);     // another mission type

  EXPECT_TRUE(results.empty());
}

TEST_F(FenceServiceTest, ReportsARefusal) {
  upload();

  ack(MAV_MISSION_NO_SPACE);

  ASSERT_EQ(results.size(), 1u);
  EXPECT_EQ(results[0].error().code, ErrorCode::kDenied);
}

TEST_F(FenceServiceTest, RetriesThenTimesOutAndCanStartAgain) {
  upload();
  upload();
  ASSERT_EQ(results.size(), 1u);
  EXPECT_EQ(results[0].error().code, ErrorCode::kConflict);

  sched.advance(20s);

  EXPECT_EQ(pipe.sent_of(MAVLINK_MSG_ID_MISSION_COUNT).size(), 4u);  // first try + max_retries
  ASSERT_EQ(results.size(), 2u);
  EXPECT_EQ(results[1].error().code, ErrorCode::kTimeout);
  upload();
  EXPECT_EQ(results.size(), 2u);
}

}  // namespace rs::vehicle
