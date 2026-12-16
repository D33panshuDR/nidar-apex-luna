#include <cstring>

#include <gtest/gtest.h>

#include "rs/lora/codec.hpp"

namespace rs::lora {
namespace {

const geo::LatLon kOrigin{-35.363262, 149.165237};

mavlink_message_t set_mode(uint32_t mode, uint8_t target = 11) {
  mavlink_message_t m;
  mavlink_msg_command_long_pack(255, 190, &m, target, 1, MAV_CMD_DO_SET_MODE, 0, MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                                static_cast<float>(mode), 0, 0, 0, 0, 0);
  return m;
}

Command encoded(LoraCodec& c, const mavlink_message_t& m) {
  auto b = c.encode(m);
  EXPECT_TRUE(b) << (b ? "" : b.error().describe());
  return std::get<Command>(*decode(*b));
}

std::vector<mavlink_message_t> decoded(LoraCodec& c, const Frame& f) {
  std::vector<mavlink_message_t> out;
  c.decode(*encode(f), [&](const mavlink_message_t& m) { out.push_back(m); });
  return out;
}

class CodecTest : public ::testing::Test {
 protected:
  LoraCodec codec{kOrigin, 255, 190};
};

struct ModeCase {
  uint32_t mode;
  Cmd cmd;
};

class CodecModeTest : public ::testing::TestWithParam<ModeCase> {};

TEST_P(CodecModeTest, SafetyModeBecomesALoraCommand) {
  LoraCodec codec{kOrigin, 255, 190};

  const auto c = encoded(codec, set_mode(GetParam().mode));

  EXPECT_EQ(c.cmd, GetParam().cmd);
  EXPECT_EQ(c.target, 11);
}

INSTANTIATE_TEST_SUITE_P(Modes, CodecModeTest,
                         ::testing::Values(ModeCase{6, Cmd::kRtl}, ModeCase{17, Cmd::kHold}, ModeCase{9, Cmd::kLand}));

TEST_F(CodecTest, PauseContinueBecomesHoldOrResume) {
  mavlink_message_t pause;
  mavlink_message_t resume;
  mavlink_msg_command_long_pack(255, 190, &pause, 11, 1, MAV_CMD_DO_PAUSE_CONTINUE, 0, 0, 0, 0, 0, 0, 0, 0);
  mavlink_msg_command_long_pack(255, 190, &resume, 11, 1, MAV_CMD_DO_PAUSE_CONTINUE, 0, 1, 0, 0, 0, 0, 0, 0);

  EXPECT_EQ(encoded(codec, pause).cmd, Cmd::kHold);
  EXPECT_EQ(encoded(codec, resume).cmd, Cmd::kResume);
}

TEST_F(CodecTest, EachCommandGetsANewCmdId) {
  const auto a = encoded(codec, set_mode(6));
  const auto b = encoded(codec, set_mode(6));

  EXPECT_NE(a.cmd_id, b.cmd_id);
}

TEST_F(CodecTest, GuidedModeIsNotCarried) {
  const auto r = codec.encode(set_mode(4));

  ASSERT_FALSE(r);
  EXPECT_EQ(r.error().code, ErrorCode::kNotImplemented);
}

class CodecCarried : public ::testing::TestWithParam<std::pair<uint32_t, bool>> {};

TEST_P(CodecCarried, CanEncodeOnlyTheCarriedMessages) {
  LoraCodec codec{kOrigin, 255, 190};

  EXPECT_EQ(codec.can_encode(GetParam().first), GetParam().second);
}

INSTANTIATE_TEST_SUITE_P(Messages, CodecCarried,
                         ::testing::Values(std::pair{MAVLINK_MSG_ID_COMMAND_LONG, true},
                                           std::pair{MAVLINK_MSG_ID_SET_POSITION_TARGET_GLOBAL_INT, true},
                                           std::pair{MAVLINK_MSG_ID_RS_DELIVERY_TASK, true},
                                           std::pair{MAVLINK_MSG_ID_RS_TARGET_ACK, true},
                                           std::pair{MAVLINK_MSG_ID_HEARTBEAT, false},
                                           std::pair{MAVLINK_MSG_ID_PARAM_SET, false},
                                           std::pair{MAVLINK_MSG_ID_RS_MODULE_STATUS, false}));

mavlink_message_t goto_msg(double lat, double lon, float alt, uint8_t frame = MAV_FRAME_GLOBAL_RELATIVE_ALT_INT) {
  mavlink_message_t m;
  mavlink_msg_set_position_target_global_int_pack(255, 190, &m, 0, 11, 1, frame, 0x0FF8, static_cast<int32_t>(std::lround(lat * 1e7)),
                                                  static_cast<int32_t>(std::lround(lon * 1e7)), alt, 0, 0, 0, 0, 0, 0, 0, 0);
  return m;
}

mavlink_message_t task_msg(uint32_t task_id, geo::LatLon at, uint8_t action = 0) {
  mavlink_message_t m;
  mavlink_msg_rs_delivery_task_pack(255, 190, &m, task_id, static_cast<int32_t>(std::lround(at.lat_deg * 1e7)),
                                    static_cast<int32_t>(std::lround(at.lon_deg * 1e7)), 9, 80, 300, 120, 12, 255, action);
  return m;
}

template <class T>
T encoded_as(LoraCodec& c, const mavlink_message_t& m) {
  auto b = c.encode(m);
  EXPECT_TRUE(b) << (b ? "" : b.error().describe());
  return std::get<T>(*decode(*b));
}

TEST_F(CodecTest, GotoBecomesAGotoFrameRelativeToTheOrigin) {
  const auto p = geo::offset(kOrigin, 120.4, -35.0);

  const auto g = encoded_as<Goto>(codec, goto_msg(p.lat_deg, p.lon_deg, 25.5F));

  EXPECT_EQ(g.target, 11);
  EXPECT_NEAR(g.east_m, 120.4, 0.051);
  EXPECT_NEAR(g.north_m, -35.0, 0.051);
  EXPECT_DOUBLE_EQ(g.alt_m, 25.5);
}

TEST_F(CodecTest, GotoGetsANewCmdIdEachTime) {
  const auto a = encoded_as<Goto>(codec, goto_msg(kOrigin.lat_deg, kOrigin.lon_deg, 20));

  const auto b = encoded_as<Goto>(codec, goto_msg(kOrigin.lat_deg, kOrigin.lon_deg, 20));

  EXPECT_NE(a.cmd_id, b.cmd_id);
}

TEST_F(CodecTest, GotoWithAmslAltitudeIsNotCarried) {
  const auto r = codec.encode(goto_msg(kOrigin.lat_deg, kOrigin.lon_deg, 600, MAV_FRAME_GLOBAL_INT));

  EXPECT_FALSE(r);
}

TEST_F(CodecTest, GotoBeyondTheDecimetreRangeIsRefused) {
  const auto far = geo::offset(kOrigin, 4000, 0);

  const auto r = codec.encode(goto_msg(far.lat_deg, far.lon_deg, 20));

  ASSERT_FALSE(r);
  EXPECT_EQ(r.error().code, ErrorCode::kInvalidArgument);
}

TEST_F(CodecTest, DeliveryTaskBecomesATaskFrame) {
  const auto t = encoded_as<Task>(codec, task_msg(513, geo::offset(kOrigin, -40.2, 77.7)));

  EXPECT_EQ(t.target, 12);
  EXPECT_FALSE(t.abort);
  EXPECT_EQ(t.task_id, 513);
  EXPECT_EQ(t.target_id, 9);
  EXPECT_NEAR(t.east_m, -40.2, 0.051);
  EXPECT_NEAR(t.north_m, 77.7, 0.051);
  EXPECT_DOUBLE_EQ(t.drop_alt_m, 8.0);
  EXPECT_EQ(t.expiry_s, 120);
}

TEST_F(CodecTest, DeliveryAbortSetsTheAbortFlag) {
  const auto t = encoded_as<Task>(codec, task_msg(513, kOrigin, 1));

  EXPECT_TRUE(t.abort);
}

TEST_F(CodecTest, TaskIdAbove65535IsRefused) {
  const auto r = codec.encode(task_msg(70000, kOrigin));

  ASSERT_FALSE(r);
  EXPECT_EQ(r.error().code, ErrorCode::kInvalidArgument);
}

TEST_F(CodecTest, TargetAckBecomesATargetAckFrame) {
  mavlink_message_t m;
  mavlink_msg_rs_target_ack_pack(255, 190, &m, 300, 4, 1, 1, 0);

  const auto a = encoded_as<TargetAck>(codec, m);

  EXPECT_EQ(a.target, 1);
  EXPECT_EQ(a.report_seq, 300);
  EXPECT_EQ(a.target_id, 4);
  EXPECT_EQ(a.ack_state, 1);
}

TEST_F(CodecTest, TaskStatusBecomesHeartbeatThenDeliveryStatus) {
  const auto ms = decoded(codec, TaskStatus{{12, 20, drone_flags::kArmed, 4}, 513, 6, 0, 1});

  ASSERT_EQ(ms.size(), 2U);
  EXPECT_EQ(ms[0].msgid, MAVLINK_MSG_ID_HEARTBEAT);
  ASSERT_EQ(ms[1].msgid, MAVLINK_MSG_ID_RS_DELIVERY_STATUS);
  mavlink_rs_delivery_status_t d;
  mavlink_msg_rs_delivery_status_decode(&ms[1], &d);
  EXPECT_EQ(d.task_id, 513U);
  EXPECT_EQ(d.phase, 6);
  EXPECT_EQ(d.kits, 1);
  EXPECT_EQ(ms[1].seq, 41);
}

TEST(CodecReport, ReportBecomesATargetReportAtItsObservationTime) {
  LoraCodec codec{kOrigin, 255, 190, [] { return int64_t{1'800'000'000'000}; }};

  const auto ms = decoded(codec, Report{{1, 30, 7, 4}, 300, 4097, 48.3, -12.5, 1.2, 87, 14, 2, 3});

  ASSERT_EQ(ms.size(), 2U);
  ASSERT_EQ(ms[1].msgid, MAVLINK_MSG_ID_RS_TARGET_REPORT);
  mavlink_rs_target_report_t r;
  mavlink_msg_rs_target_report_decode(&ms[1], &r);
  const auto at = geo::from_enu(kOrigin, {48.3, -12.5, 0});
  EXPECT_EQ(r.lat, static_cast<int32_t>(std::lround(at.lat_deg * 1e7)));
  EXPECT_EQ(r.lon, static_cast<int32_t>(std::lround(at.lon_deg * 1e7)));
  EXPECT_EQ(r.report_seq, 300U);
  EXPECT_EQ(r.track_id, 4097);
  EXPECT_EQ(r.sigma_cm, 120);
  EXPECT_EQ(r.confidence, 87);
  EXPECT_EQ(r.n_obs, 14);
  EXPECT_EQ(r.multiplicity, 2);
  EXPECT_EQ(r.observed_unix_us, 1'799'999'997'000'000ULL);
}

TEST_F(CodecTest, GotoAckBecomesAStatustextNotACommandAck) {
  const auto ms = decoded(codec, Ack{{11, 3, drone_flags::kArmed, 4}, Cmd::kGoto, CmdResult::kFailed, 7});

  ASSERT_EQ(ms.size(), 2U);
  ASSERT_EQ(ms[1].msgid, MAVLINK_MSG_ID_STATUSTEXT);
  mavlink_statustext_t t;
  mavlink_msg_statustext_decode(&ms[1], &t);
  EXPECT_EQ(t.severity, MAV_SEVERITY_WARNING);
  EXPECT_NE(std::string(t.text, strnlen(t.text, sizeof(t.text))).find("goto refused"), std::string::npos);
}

TEST_F(CodecTest, StatusBecomesHeartbeatThenCompactWithPairedSeq) {
  const StatusPos p{{11, 7, drone_flags::kArmed | drone_flags::kFcOk, 4}, 87, 100.0, -50.0};

  const auto ms = decoded(codec, p);

  ASSERT_EQ(ms.size(), 2U);
  EXPECT_EQ(ms[0].msgid, MAVLINK_MSG_ID_HEARTBEAT);
  EXPECT_EQ(ms[1].msgid, MAVLINK_MSG_ID_RS_VEHICLE_STATUS_COMPACT);
  EXPECT_EQ(ms[0].seq, 14);
  EXPECT_EQ(ms[1].seq, 15);
  EXPECT_EQ(ms[0].sysid, 11);
  EXPECT_EQ(ms[0].compid, MAV_COMP_ID_AUTOPILOT1);
  EXPECT_EQ(mavlink_msg_heartbeat_get_custom_mode(&ms[0]), 4U);
  EXPECT_TRUE(mavlink_msg_heartbeat_get_base_mode(&ms[0]) & MAV_MODE_FLAG_SAFETY_ARMED);
}

TEST_F(CodecTest, CompactCarriesPositionFromTheOrigin) {
  const auto ms = decoded(codec, StatusPos{{11, 7, 0, 4}, 87, 100.0, -50.0});

  mavlink_rs_vehicle_status_compact_t c;
  mavlink_msg_rs_vehicle_status_compact_decode(&ms[1], &c);
  const auto want = geo::offset(kOrigin, 100.0, -50.0);
  EXPECT_NEAR(c.lat / 1e7, want.lat_deg, 1e-7);
  EXPECT_NEAR(c.lon / 1e7, want.lon_deg, 1e-7);
  EXPECT_EQ(c.battery_pct, 87);
}

TEST_F(CodecTest, CompactMergesTheLastAuxHalf) {
  (void)decoded(codec, StatusAux{{11, 8, 0, 4}, 80, 30.5, 3, 0.5, 3, 1});

  const auto ms = decoded(codec, StatusPos{{11, 9, 0, 4}, 79, 0.0, 0.0});

  mavlink_rs_vehicle_status_compact_t c;
  mavlink_msg_rs_vehicle_status_compact_decode(&ms[1], &c);
  EXPECT_EQ(c.alt_rel_dm, 305);
  EXPECT_EQ(c.gps_fix, 3);
  EXPECT_EQ(c.hdop_cm, 50);
  EXPECT_EQ(c.task_state, 3);
  EXPECT_EQ(c.battery_pct, 79);
}

TEST_F(CodecTest, UnknownPositionIsZeroZero) {
  const auto ms = decoded(codec, StatusPos{{11, 7, 0, 0}, std::nullopt, std::nullopt, std::nullopt});

  mavlink_rs_vehicle_status_compact_t c;
  mavlink_msg_rs_vehicle_status_compact_decode(&ms[1], &c);
  EXPECT_EQ(c.lat, 0);
  EXPECT_EQ(c.lon, 0);
  EXPECT_EQ(c.battery_pct, UINT8_MAX);
}

TEST_F(CodecTest, AckBecomesHeartbeatThenCommandAck) {
  const auto ms = decoded(codec, Ack{{11, 3, drone_flags::kArmed, 6}, Cmd::kRtl, CmdResult::kOk, 9});

  ASSERT_EQ(ms.size(), 2U);
  EXPECT_EQ(mavlink_msg_heartbeat_get_custom_mode(&ms[0]), 6U);  // first, so the mode check after the ACK passes
  ASSERT_EQ(ms[1].msgid, MAVLINK_MSG_ID_COMMAND_ACK);
  EXPECT_EQ(mavlink_msg_command_ack_get_command(&ms[1]), MAV_CMD_DO_SET_MODE);
  EXPECT_EQ(mavlink_msg_command_ack_get_result(&ms[1]), MAV_RESULT_ACCEPTED);
  EXPECT_EQ(mavlink_msg_command_ack_get_target_system(&ms[1]), 255);
}

TEST_F(CodecTest, FailedAckIsAFailedCommandAck) {
  const auto ms = decoded(codec, Ack{{11, 3, 0, 4}, Cmd::kLand, CmdResult::kNoFc, 9});

  EXPECT_EQ(mavlink_msg_command_ack_get_result(&ms[1]), MAV_RESULT_FAILED);
}

TEST_F(CodecTest, AlertBecomesAWarningStatustext) {
  const auto ms = decoded(codec, Alert{{11, 4, drone_flags::kFailsafe, 6}, 1, 6});

  ASSERT_EQ(ms[1].msgid, MAVLINK_MSG_ID_STATUSTEXT);
  mavlink_statustext_t st{};
  mavlink_msg_statustext_decode(&ms[1], &st);  // decode: MAVLink 2 trims trailing zeros of the payload
  EXPECT_EQ(std::string(st.text, strnlen(st.text, sizeof st.text)), "LoRa: FC failsafe, now RTL");
  EXPECT_EQ(st.severity, MAV_SEVERITY_WARNING);
}

TEST_F(CodecTest, GarbageCountsAsADecodeError) {
  std::vector<mavlink_message_t> out;
  const std::vector<uint8_t> junk{0x70, 1, 2};

  codec.decode(junk, [&](const mavlink_message_t& m) { out.push_back(m); });

  EXPECT_TRUE(out.empty());
  EXPECT_EQ(codec.decode_errors(), 1U);
}

TEST_F(CodecTest, GcsFrameFromTheAirIsADecodeError) {
  const auto ms = decoded(codec, Command{1, 11, Cmd::kRtl, 1});

  EXPECT_TRUE(ms.empty());
  EXPECT_EQ(codec.decode_errors(), 1U);
}

}  // namespace
}  // namespace rs::lora
