#include <gtest/gtest.h>

#include "rs/mavlink/util.hpp"

namespace rs::mav {

TEST(MavlinkUtil, NamesAndModes) {
  EXPECT_EQ(msg_name(MAVLINK_MSG_ID_HEARTBEAT), "HEARTBEAT");
  EXPECT_EQ(msg_name(MAVLINK_MSG_ID_RS_TARGET_REPORT), "RS_TARGET_REPORT");
  EXPECT_EQ(msg_id("GLOBAL_POSITION_INT"), 33u);
  EXPECT_FALSE(msg_id("NOPE").has_value());
  EXPECT_EQ(copter_mode_number("guided"), 4u);
  EXPECT_EQ(copter_mode_name(6), "RTL");
  EXPECT_FALSE(copter_mode_number("WARP").has_value());
}

TEST(MavlinkUtil, CustomMessageRoundTrip) {
  mavlink_message_t m;
  mavlink_msg_rs_target_report_pack(1, 191, &m, 123456789ULL, -353632620, 1491652370, 17, 250, 90, 2, 0, 5, 3);
  const auto bytes = to_bytes(m);
  mavlink_message_t out{};
  mavlink_status_t st{};
  mavlink_message_t rx{};
  mavlink_status_t rst{};
  uint8_t r = MAVLINK_FRAMING_INCOMPLETE;
  for (uint8_t b : bytes) r = mavlink_frame_char_buffer(&rx, &rst, b, &out, &st);
  ASSERT_EQ(r, MAVLINK_FRAMING_OK);
  mavlink_rs_target_report_t t;
  mavlink_msg_rs_target_report_decode(&out, &t);
  EXPECT_EQ(t.report_seq, 17u);
  EXPECT_EQ(t.sigma_cm, 250);
  EXPECT_EQ(t.multiplicity, 2);
  EXPECT_EQ(t.track_id, 5);
  EXPECT_EQ(t.n_obs, 3);
}

namespace {
mavlink_message_t reparse(const mavlink_message_t& m) {
  const auto bytes = to_bytes(m);
  mavlink_message_t out{};
  mavlink_status_t st{};
  mavlink_message_t rx{};
  mavlink_status_t rst{};
  for (uint8_t b : bytes) mavlink_frame_char_buffer(&rx, &rst, b, &out, &st);
  return out;
}
}  // namespace

TEST(MavlinkUtil, DeliveryTaskRoundTrip) {
  mavlink_message_t m;
  mavlink_msg_rs_delivery_task_pack(255, 190, &m, 9001, -353631000, 1491653000, 4, 50, 140, 300, 11, 255, 0);

  const auto out = reparse(m);
  mavlink_rs_delivery_task_t r;
  mavlink_msg_rs_delivery_task_decode(&out, &r);

  EXPECT_EQ(out.msgid, MAVLINK_MSG_ID_RS_DELIVERY_TASK);
  EXPECT_EQ(r.task_id, 9001u);
  EXPECT_EQ(r.target_system, 11);
  EXPECT_EQ(r.drop_alt_dm, 50);
}

TEST(MavlinkUtil, DeliveryStatusAndModuleStatusRoundTrip) {
  mavlink_message_t a;
  mavlink_message_t b;
  mavlink_msg_rs_delivery_status_pack(11, 191, &a, 9001, 6, 2, 0);
  mavlink_msg_rs_module_status_pack(11, 191, &b, 120, 100, 2, 0x0b, 3);

  const auto oa = reparse(a);
  const auto ob = reparse(b);

  EXPECT_EQ(mavlink_msg_rs_delivery_status_get_phase(&oa), 6);
  EXPECT_EQ(mavlink_msg_rs_delivery_status_get_task_id(&oa), 9001u);
  EXPECT_EQ(mavlink_msg_rs_module_status_get_health(&ob), 0x0b);
  EXPECT_EQ(msg_name(MAVLINK_MSG_ID_RS_MODULE_STATUS), "RS_MODULE_STATUS");
}

}  // namespace rs::mav

namespace rs::mav {

TEST(MavlinkUtil, CommandByNameAcceptsFullShortAndNumericForms) {
  EXPECT_EQ(command_by_name("MAV_CMD_DO_SET_SERVO"), MAV_CMD_DO_SET_SERVO);
  EXPECT_EQ(command_by_name("do_set_servo"), MAV_CMD_DO_SET_SERVO);
  EXPECT_EQ(command_by_name("183"), 183);
  EXPECT_EQ(command_by_name("REQUEST_MESSAGE"), MAV_CMD_REQUEST_MESSAGE);
}

TEST(MavlinkUtil, CommandByNameRejectsUnknownAndOutOfRange) {
  EXPECT_FALSE(command_by_name("NOT_A_COMMAND"));
  EXPECT_FALSE(command_by_name("65536"));
  EXPECT_FALSE(command_by_name("-1"));
  EXPECT_FALSE(command_by_name(""));
}

TEST(MavlinkUtil, CommandFullNameFallsBackToTheNumber) {
  EXPECT_EQ(command_full_name(MAV_CMD_COMPONENT_ARM_DISARM), "MAV_CMD_COMPONENT_ARM_DISARM");
  EXPECT_EQ(command_full_name(65000), "CMD_65000");
}

TEST(MavlinkUtil, ToTextPrintsEveryFieldByName) {
  mavlink_message_t m;
  mavlink_msg_attitude_pack(1, 1, &m, 1234, 0.5F, -0.25F, 1.0F, 0, 0, 0);

  EXPECT_EQ(to_text(m), "ATTITUDE {time_boot_ms: 1234, roll: 0.5, pitch: -0.25, yaw: 1, rollspeed: 0, pitchspeed: 0, yawspeed: 0}");
}

TEST(MavlinkUtil, ToTextPrintsCharArraysAsStringsAndRestoresTrimmedZeros) {
  mavlink_message_t m;
  const char id[16] = "WPNAV_SPEED";  // the pack function copies the whole field
  mavlink_msg_param_value_pack(1, 1, &m, id, 500.0F, MAV_PARAM_TYPE_REAL32, 900, 0);

  EXPECT_EQ(to_text(m), "PARAM_VALUE {param_id: \"WPNAV_SPEED\", param_value: 500, param_type: 9, param_count: 900, param_index: 0}");
}

TEST(MavlinkUtil, ToTextPrintsNumericArrays) {
  mavlink_message_t m;
  std::array<float, 58> data{};
  data[0] = 1.5F;
  data[1] = -2.0F;
  const char name[10] = "x";
  mavlink_msg_debug_float_array_pack(1, 1, &m, 7, name, 3, data.data());

  EXPECT_TRUE(to_text(m).starts_with("DEBUG_FLOAT_ARRAY {time_usec: 7, name: \"x\", array_id: 3, data: [1.5, -2, 0,"))
      << to_text(m);
}

TEST(MavlinkUtil, ToTextNamesUnknownMessagesById) {
  mavlink_message_t m{};
  m.msgid = 16777000;
  m.len = 3;

  EXPECT_EQ(to_text(m), "MSG_16777000 (3 bytes, not in the dialect)");
}

}  // namespace rs::mav
