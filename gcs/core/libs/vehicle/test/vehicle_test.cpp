#include <gtest/gtest.h>

#include "fake_autopilot.hpp"
#include "rs/vehicle/gcs_heartbeat.hpp"
#include "rs/vehicle/vehicle.hpp"

namespace rs::vehicle {
using namespace std::chrono_literals;
using test::FakeArduCopter;
using test::FakePipeline;

class VehicleTest : public ::testing::Test {
 protected:
  VehicleTest() {
    vc.callsign = "D1";
    vc.id = {11};
    pol.telemetry.rates_hz = {{"GLOBAL_POSITION_INT", 5}, {"SYS_STATUS", 2}};
    v = std::make_unique<ArduCopterVehicle>(
        VehicleDeps{pipe, sched, vc, pol, 255, 190, std::make_shared<NullLogger>(), bus});
  }
  void connect() {
    ap.heartbeat();
    sched.advance(10ms);
  }
  Done rec() {
    return [this](Status s) { results.push_back(std::move(s)); };
  }
  bool has_event(std::string_view type) {
    for (const auto& e : bus.last(500)) if (e.type == type) return true;
    return false;
  }

  ManualScheduler sched;
  FakePipeline pipe{sched};
  FakeArduCopter ap{pipe, 11};
  VehicleConfig vc;
  PolicyConfig pol;
  EventBus bus{std::make_shared<NullLogger>(), 2000};
  std::unique_ptr<ArduCopterVehicle> v;
  std::vector<Status> results;
};

TEST_F(VehicleTest, CommandsFailFastWhenNotConnected) {
  v->arm(false, {}, rec());
  sched.advance(10ms);
  ASSERT_EQ(results.size(), 1u);
  EXPECT_EQ(results[0].error().code, ErrorCode::kVehicleUnavailable);
  EXPECT_TRUE(pipe.commands_sent().empty());
}

TEST_F(VehicleTest, ConnectRequestsStreamsAndTracksMode) {
  connect();
  EXPECT_TRUE(v->telemetry()->connected);
  EXPECT_EQ(v->telemetry()->mode, "STABILIZE");
  EXPECT_TRUE(has_event("VehicleConnected"));
  int intervals = 0;
  for (auto c : pipe.commands_sent()) intervals += c == MAV_CMD_SET_MESSAGE_INTERVAL;
  EXPECT_EQ(intervals, 2);
}

TEST_F(VehicleTest, LostAfterHeartbeatSilenceAndReconnects) {
  connect();
  sched.advance(5s);
  EXPECT_FALSE(v->telemetry()->connected);
  EXPECT_TRUE(has_event("VehicleLost"));
  connect();
  EXPECT_TRUE(v->telemetry()->connected);
}

TEST_F(VehicleTest, LoraOnlyLinkWaitsLongerBeforeVehicleLost) {
  pipe.state = comms::CompositeLinkState::kLoraOnly;
  connect();
  ap.position(10);  // no stream re-request, whose answer would refresh the heartbeat

  sched.advance(10s);

  EXPECT_TRUE(v->telemetry()->connected);
  EXPECT_FALSE(has_event("VehicleLost"));
}

TEST_F(VehicleTest, LoraOnlyLinkStillLosesASilentVehicle) {
  pipe.state = comms::CompositeLinkState::kLoraOnly;
  connect();
  ap.position(10);  // streams are flowing, so no stream re-request (which the fake answers with a heartbeat)

  sched.advance(13s);

  EXPECT_FALSE(v->telemetry()->connected);
  EXPECT_TRUE(has_event("VehicleLost"));
}

mavlink_message_t compact(int32_t lat, int32_t lon, int16_t alt_dm, uint8_t battery) {
  mavlink_message_t m;
  mavlink_msg_rs_vehicle_status_compact_pack(11, 1, &m, lat, lon, alt_dm, 150, 5, 0, battery, 3, 0, 0);
  return m;
}

TEST_F(VehicleTest, CompactStatusFillsPositionWhenIpTelemetryIsStale) {
  connect();
  ap.position(10);
  sched.advance(3s);

  pipe.deliver(compact(-353600000, 1491600000, 205, 64));

  EXPECT_DOUBLE_EQ(v->telemetry()->lat_deg, -35.36);
  EXPECT_DOUBLE_EQ(v->telemetry()->lon_deg, 149.16);
  EXPECT_FLOAT_EQ(v->telemetry()->alt_rel_m, 20.5f);
  EXPECT_EQ(v->telemetry()->battery_pct, 64);
  EXPECT_FLOAT_EQ(v->telemetry()->hdop, 1.5f);
}

TEST_F(VehicleTest, CompactStatusIsIgnoredWhileIpTelemetryIsFresh) {
  connect();
  ap.position(10);

  pipe.deliver(compact(-353600000, 1491600000, 205, 64));

  EXPECT_FLOAT_EQ(v->telemetry()->alt_rel_m, 10.f);
  EXPECT_DOUBLE_EQ(v->telemetry()->lat_deg, -35.363262);
}

TEST_F(VehicleTest, CompactStatusUnknownValuesLeaveTelemetryUnchanged) {
  connect();
  ap.position(10);
  sched.advance(3s);

  pipe.deliver(compact(0, 0, INT16_MIN, UINT8_MAX));

  EXPECT_FLOAT_EQ(v->telemetry()->alt_rel_m, 10.f);
  EXPECT_DOUBLE_EQ(v->telemetry()->lat_deg, -35.363262);
  EXPECT_EQ(v->telemetry()->battery_pct, -1);
}

TEST_F(VehicleTest, RebootIsDetectedFromBootTime) {
  connect();
  ap.position(0, 60000);
  ap.position(0, 1000);
  EXPECT_EQ(v->telemetry()->reboots, 1u);
  EXPECT_TRUE(has_event("VehicleRebooted"));
}

TEST_F(VehicleTest, SetModeIsVerifiedByHeartbeat) {
  connect();
  v->set_mode("GUIDED", {}, rec());
  sched.advance(500ms);
  ASSERT_EQ(results.size(), 1u);
  EXPECT_TRUE(results[0]) << results[0].error().describe();
  EXPECT_EQ(v->telemetry()->mode, "GUIDED");
}

TEST_F(VehicleTest, SetModeAckedButNeverReportedFails) {
  connect();
  ap.ignore_mode_change = true;
  v->set_mode("GUIDED", {}, rec());
  sched.advance(5s);
  ASSERT_EQ(results.size(), 1u);
  ASSERT_FALSE(results[0]);
  EXPECT_EQ(results[0].error().code, ErrorCode::kFailed);
}

TEST_F(VehicleTest, UnknownModeIsInvalidArgument) {
  connect();
  v->set_mode("WARP", {}, rec());
  sched.advance(10ms);
  ASSERT_EQ(results.size(), 1u);
  EXPECT_EQ(results[0].error().code, ErrorCode::kInvalidArgument);
}

TEST_F(VehicleTest, TakeoffSequenceGuidedArmTakeoff) {
  connect();
  v->takeoff(14, {.actor = "op"}, rec());
  sched.advance(2s);
  ASSERT_EQ(results.size(), 1u);
  EXPECT_TRUE(results[0]) << results[0].error().describe();
  EXPECT_TRUE(ap.armed);
  EXPECT_EQ(ap.mode, 4u);
  EXPECT_FLOAT_EQ(ap.target_alt, 14.f);
  std::vector<uint16_t> seq;
  for (auto c : ap.received) if (c != MAV_CMD_SET_MESSAGE_INTERVAL) seq.push_back(c);
  EXPECT_EQ(seq, (std::vector<uint16_t>{MAV_CMD_DO_SET_MODE, MAV_CMD_COMPONENT_ARM_DISARM, MAV_CMD_NAV_TAKEOFF}));
}

TEST_F(VehicleTest, TakeoffArmFailureIsReportedWithCause) {
  connect();
  ap.arm_ok = false;
  v->takeoff(10, {}, rec());
  sched.advance(2s);
  ASSERT_EQ(results.size(), 1u);
  ASSERT_FALSE(results[0]);
  EXPECT_NE(results[0].error().describe().find("arm step"), std::string::npos);
  EXPECT_FALSE(ap.armed);
}

TEST_F(VehicleTest, TakeoffRejectsBadAltitudes) {
  connect();
  v->takeoff(0.2f, {}, rec());
  v->takeoff(500, {}, rec());
  v->takeoff(NAN, {}, rec());
  sched.advance(10ms);
  ASSERT_EQ(results.size(), 3u);
  for (auto& r : results) EXPECT_EQ(r.error().code, ErrorCode::kInvalidArgument);
}

TEST_F(VehicleTest, GotoNeedsGuidedAndArmedThenSendsPositionTarget) {
  connect();
  v->goto_position({-35.36, 149.16, 20}, {}, rec());
  sched.advance(10ms);
  ASSERT_EQ(results.size(), 1u);
  EXPECT_EQ(results[0].error().code, ErrorCode::kConflict);
  v->takeoff(10, {}, rec());
  sched.advance(2s);
  v->goto_position({-35.36, 149.16, 20}, {}, rec());
  sched.advance(10ms);
  ASSERT_EQ(results.size(), 3u);
  EXPECT_TRUE(results[2]);
  const auto sp = pipe.sent_of(MAVLINK_MSG_ID_SET_POSITION_TARGET_GLOBAL_INT);
  ASSERT_EQ(sp.size(), 1u);
  mavlink_set_position_target_global_int_t t;
  mavlink_msg_set_position_target_global_int_decode(&sp[0], &t);
  EXPECT_EQ(t.lat_int, -353600000);
  EXPECT_EQ(t.coordinate_frame, MAV_FRAME_GLOBAL_RELATIVE_ALT_INT);
  EXPECT_EQ(t.type_mask, 0x0FF8);
  EXPECT_FLOAT_EQ(t.alt, 20.f);
}

TEST_F(VehicleTest, RtlLandHoldAreSafetyModeChanges) {
  connect();
  v->takeoff(10, {}, rec());
  sched.advance(2s);
  v->return_to_launch({}, rec());
  sched.advance(1s);
  EXPECT_EQ(ap.mode, 6u);
  v->land({}, rec());
  sched.advance(1s);
  EXPECT_EQ(ap.mode, 9u);
  v->hold({}, rec());
  sched.advance(1s);
  EXPECT_EQ(ap.mode, 17u);
  ASSERT_EQ(results.size(), 4u);
  for (auto& r : results) EXPECT_TRUE(r);
}

TEST_F(VehicleTest, HoldOnDisarmedVehicleIsNoop) {
  connect();
  v->hold({}, rec());
  sched.advance(10ms);
  ASSERT_EQ(results.size(), 1u);
  EXPECT_TRUE(results[0]);
}

TEST_F(VehicleTest, DisarmInAirNeedsForce) {
  connect();
  v->takeoff(10, {}, rec());
  sched.advance(2s);
  ap.position(10);
  v->disarm(false, {}, rec());
  sched.advance(10ms);
  ASSERT_EQ(results.size(), 2u);
  EXPECT_EQ(results[1].error().code, ErrorCode::kRejectedByPolicy);
  EXPECT_TRUE(ap.armed);
}

TEST_F(VehicleTest, SetHomeKeepsTheHomeAltitudeAndTheFullPrecision) {
  connect();
  mavlink_message_t m;
  const float q[4] = {};
  mavlink_msg_home_position_pack(11, 1, &m, -353632620, 1491652370, 584000, 0, 0, 0, q, 0, 0, 0, 0);
  pipe.deliver(m);

  v->set_home(-35.3630001, 149.1650003, {}, rec());
  sched.advance(1s);

  ASSERT_EQ(results.size(), 1u);
  EXPECT_TRUE(results[0]);
  const auto sent = pipe.sent_of(MAVLINK_MSG_ID_COMMAND_INT);
  ASSERT_EQ(sent.size(), 1u);
  mavlink_command_int_t c;
  mavlink_msg_command_int_decode(&sent[0], &c);
  EXPECT_EQ(c.command, MAV_CMD_DO_SET_HOME);
  EXPECT_EQ(c.frame, MAV_FRAME_GLOBAL);
  EXPECT_EQ(c.x, -353630001);
  EXPECT_EQ(c.y, 1491650003);
  EXPECT_FLOAT_EQ(c.z, 584.F);
  EXPECT_FLOAT_EQ(c.param1, 0.F);
}

TEST_F(VehicleTest, SetHomeRefusesWhatArduPilotWouldMisread) {
  connect();
  v->set_home(0, 0, {}, rec());
  v->set_home(std::nan(""), 149.0, {}, rec());
  v->set_home(91, 149.0, {}, rec());
  v->takeoff(10, {}, rec());
  sched.advance(2s);
  v->set_home(-35.3630001, 149.1650003, {}, rec());  // flying, and no home altitude was ever received
  sched.advance(1s);

  ASSERT_EQ(results.size(), 5u);
  for (int i : {0, 1, 2}) EXPECT_EQ(results[static_cast<size_t>(i)].error().code, ErrorCode::kInvalidArgument);
  EXPECT_EQ(results[4].error().code, ErrorCode::kConflict);
  EXPECT_TRUE(pipe.sent_of(MAVLINK_MSG_ID_COMMAND_INT).empty());
}

TEST_F(VehicleTest, ServoValidation) {
  connect();
  v->set_servo(9, 1900, {}, rec());
  v->set_servo(0, 1900, {}, rec());
  v->set_servo(9, 3000, {}, rec());
  sched.advance(1s);
  ASSERT_EQ(results.size(), 3u);
  EXPECT_EQ(results[0].error().code, ErrorCode::kInvalidArgument);  // sync validation completes first
  EXPECT_EQ(results[1].error().code, ErrorCode::kInvalidArgument);
  EXPECT_TRUE(results[2]);
}

TEST_F(VehicleTest, ParamGetSetVerifiedAndReadOnlyDetected) {
  connect();
  std::vector<Result<float>> pr;
  v->get_param("RTL_ALT", [&](Result<float> r) { pr.push_back(r); });
  v->set_param("FS_GCS_ENABLE", 2, "op", [&](Result<float> r) { pr.push_back(r); });
  v->set_param("STAT_RUNTIME", 5, "op", [&](Result<float> r) { pr.push_back(r); });
  v->get_param("NO_SUCH_PARAM", [&](Result<float> r) { pr.push_back(r); });
  sched.advance(20s);
  ASSERT_EQ(pr.size(), 4u);
  EXPECT_FLOAT_EQ(*pr[0], 1500.f);
  EXPECT_FLOAT_EQ(*pr[1], 2.f);
  EXPECT_EQ(pr[2].error().code, ErrorCode::kDenied);
  EXPECT_EQ(pr[3].error().code, ErrorCode::kTimeout);
  EXPECT_FLOAT_EQ(ap.params["FS_GCS_ENABLE"], 2.f);
  EXPECT_TRUE(has_event("ParamSet"));
}

TEST_F(VehicleTest, RefusedSetOfASmallValueIsNotReportedAsDone) {
  connect();
  ap.params["COMPASS_SMALL"] = 0.f;
  ap.read_only.insert("COMPASS_SMALL");
  std::vector<Result<float>> pr;

  v->set_param("COMPASS_SMALL", 0.00005f, "op", [&](Result<float> r) { pr.push_back(r); });
  sched.advance(1s);

  ASSERT_EQ(pr.size(), 1u);
  EXPECT_EQ(pr[0].error().code, ErrorCode::kDenied);
}

TEST_F(VehicleTest, FetchParamsReadsTheWholeList) {
  connect();

  v->fetch_params(rec());
  EXPECT_EQ(v->params().state, ParamTable::State::kLoading);
  sched.advance(1s);

  ASSERT_EQ(results.size(), 1u);
  EXPECT_TRUE(results[0]);
  EXPECT_EQ(v->params().state, ParamTable::State::kReady);
  EXPECT_EQ(v->params().values, ap.params);
  EXPECT_EQ(v->params().received, v->params().expected);
}

TEST_F(VehicleTest, FetchParamsAsksAgainForTheOnesThatWereLost) {
  connect();
  ap.drop_lists = 1;
  ap.lose_from_list = {0, 2};
  ap.drop_params = 1;  // and the first re-request is lost too

  v->fetch_params(rec());
  sched.advance(20s);

  ASSERT_EQ(results.size(), 1u);
  EXPECT_TRUE(results[0]);
  EXPECT_EQ(v->params().values, ap.params);
  EXPECT_EQ(v->params().received, 3u);
}

TEST_F(VehicleTest, FetchParamsFromASilentVehicleFailsAndCanBeRepeated) {
  connect();
  ap.drop_lists = 100;
  v->fetch_params(rec());
  sched.advance(60s);
  ASSERT_EQ(results.size(), 1u);
  EXPECT_EQ(results[0].error().code, ErrorCode::kTimeout);
  EXPECT_EQ(v->params().state, ParamTable::State::kNone);
  EXPECT_FALSE(v->params().error.empty());

  ap.drop_lists = 0;
  connect();  // the minute of silence also ended the connection
  v->fetch_params(rec());
  sched.advance(1s);

  ASSERT_EQ(results.size(), 2u);
  EXPECT_TRUE(results[1]);
  EXPECT_TRUE(v->params().error.empty());
}

TEST_F(VehicleTest, FetchParamsThatStaysIncompleteReportsHowManyArrived) {
  connect();
  ap.lose_from_list = {1};
  ap.drop_params = 100;

  v->fetch_params(rec());
  sched.advance(60s);

  ASSERT_EQ(results.size(), 1u);
  EXPECT_TRUE(results[0]);
  EXPECT_EQ(v->params().received, 2u);
  EXPECT_EQ(v->params().expected, 3u);
}

TEST_F(VehicleTest, SecondFetchWhileLoadingIsAConflict) {
  connect();
  v->fetch_params(rec());
  v->fetch_params(rec());
  ASSERT_EQ(results.size(), 1u);
  EXPECT_EQ(results[0].error().code, ErrorCode::kConflict);
}

TEST_F(VehicleTest, SetParamUpdatesTheTableAndTheEventNamesTheOldValue) {
  connect();
  v->fetch_params(rec());
  sched.advance(1s);

  v->set_param("RTL_ALT", 2000, "op", [](const Result<float>&) {});
  sched.advance(1s);

  EXPECT_FLOAT_EQ(v->params().values.at("RTL_ALT"), 2000.f);
  const auto evs = bus.last(1);
  ASSERT_EQ(evs.size(), 1u);
  EXPECT_EQ(evs[0].type, "ParamSet");
  EXPECT_FLOAT_EQ(evs[0].details["old_value"].get<float>(), 1500.f);
}

TEST_F(VehicleTest, ParamRefusedWithoutIpRoute) {
  connect();
  pipe.state = comms::CompositeLinkState::kNoLink;
  std::vector<Result<float>> pr;
  v->get_param("RTL_ALT", [&](Result<float> r) { pr.push_back(r); });
  ASSERT_EQ(pr.size(), 1u);
  EXPECT_EQ(pr[0].error().code, ErrorCode::kNoRoute);
}

TEST(GcsHeartbeat, SendsToAllPeersAndCanBeSuppressed) {
  ManualScheduler s;
  FakePipeline p{s};
  GcsHeartbeat hb(p, s, {{11}, {12}}, 1.0, 255, 190, std::make_shared<NullLogger>());
  s.advance(3500ms);
  EXPECT_EQ(p.sent_of(MAVLINK_MSG_ID_HEARTBEAT).size(), 6u);
  hb.set_suppressed(true);
  s.advance(3s);
  EXPECT_EQ(p.sent_of(MAVLINK_MSG_ID_HEARTBEAT).size(), 6u);
}

}  // namespace rs::vehicle
