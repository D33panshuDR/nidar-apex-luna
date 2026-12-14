#include <gtest/gtest.h>

#include "fake_vehicle.hpp"
#include "rs/app/preflight.hpp"

namespace rs::app {
using test::FakeVehicle;
using namespace std::chrono_literals;

class PreflightTest : public ::testing::Test {
 protected:
  PreflightTest() {
    policy.geofence.polygon.vertices = {{-35.361462, 149.163037}, {-35.361462, 149.167437},
                                        {-35.365062, 149.167437}, {-35.365062, 149.163037}};
    policy.geofence.max_alt_m = 60;
    v.t.battery_v = 12.4f;
    in.now = TimePoint{} + 100s;
    in.params = {{"FS_GCS_ENABLE", 1}, {"FS_THR_ENABLE", 1},   {"ARMING_SKIPCHK", 0},
                 {"FENCE_ENABLE", 1},  {"BATT_FS_LOW_ACT", 2}, {"BATT_LOW_VOLT", 10.5f}};
    in.module = ModuleRow{.sysid = 11, .role = 2, .health = 0x0B, .last_rx = in.now};
  }
  std::vector<PreflightCheck> run() {
    in.view = {&v.cfg, v.telemetry(), v.link, 0, 20, in.view.uplink};
    return evaluate_preflight(in, policy);
  }
  PreflightCheck check(std::string_view id) {
    for (auto& c : run()) {
      if (c.id == id) return c;
    }
    ADD_FAILURE() << "no check " << id;
    return {};
  }

  FakeVehicle v{"D1", 11};
  PolicyConfig policy;
  PreflightInput in{.view = {.uplink = comms::UplinkState::kOk}};
};

TEST_F(PreflightTest, AReadyDronePassesEverything) {
  for (const auto& c : run()) EXPECT_EQ(c.result, CheckResult::kPass) << c.id << ": " << c.detail;
  EXPECT_EQ(overall(run()), CheckResult::kPass);
}

// The state of the 2026-12-14 field flights, which nothing in the GCS pointed out.
TEST_F(PreflightTest, FieldDayProblemsAreAllNamed) {
  in.view.uplink = comms::UplinkState::kBlocked;
  v.t.lat_deg = 23.2917;
  in.params["FS_GCS_ENABLE"] = 0;
  in.params["ARMING_SKIPCHK"] = 1046014;
  in.module.reset();

  EXPECT_EQ(check("uplink").result, CheckResult::kFail);
  EXPECT_EQ(check("geofence").result, CheckResult::kFail);
  EXPECT_EQ(check("gcs_failsafe").result, CheckResult::kWarn);
  EXPECT_EQ(check("arming_checks").result, CheckResult::kWarn);
  EXPECT_NE(check("arming_checks").detail.find("GPS"), std::string::npos);
  EXPECT_EQ(check("rs_air").result, CheckResult::kWarn);
  EXPECT_EQ(overall(run()), CheckResult::kFail);
}

TEST_F(PreflightTest, UnreadParametersAreUnknownNotPassed) {
  in.params.clear();

  EXPECT_EQ(check("gcs_failsafe").result, CheckResult::kUnknown);
  EXPECT_EQ(check("arming_checks").result, CheckResult::kUnknown);
  EXPECT_EQ(check("batt_failsafe").result, CheckResult::kUnknown);
  EXPECT_EQ(overall(run()), CheckResult::kWarn);
}

TEST_F(PreflightTest, OlderFirmwareUsesArmingCheckWithTheOppositeMeaning) {
  in.params.erase("ARMING_SKIPCHK");
  in.params["ARMING_CHECK"] = 1;
  EXPECT_EQ(check("arming_checks").result, CheckResult::kPass);
  in.params["ARMING_CHECK"] = 0;
  EXPECT_EQ(check("arming_checks").result, CheckResult::kWarn);
}

TEST_F(PreflightTest, LowVoltageFailsEvenWhenThePercentageLooksFine) {
  v.t.battery_v = 10.4f;
  EXPECT_EQ(check("battery").result, CheckResult::kFail);
  v.t.battery_v = 12.4f;
  v.t.battery_pct = 10;
  EXPECT_EQ(check("battery").result, CheckResult::kFail);
}

TEST_F(PreflightTest, GpsAndLinkAndAnotherGcs) {
  v.t.sats = 4;
  EXPECT_EQ(check("position").result, CheckResult::kWarn);
  v.t.gps_fix = 2;
  EXPECT_EQ(check("position").result, CheckResult::kFail);
  in.duplicate_gcs = true;
  EXPECT_EQ(check("uplink").result, CheckResult::kWarn);
  v.link = comms::CompositeLinkState::kIpDegraded;
  EXPECT_EQ(check("link").result, CheckResult::kWarn);
  v.t.connected = false;
  EXPECT_EQ(check("link").result, CheckResult::kFail);
}

TEST_F(PreflightTest, RsAirHealthFollowsTheRole) {
  in.module->health = 0x03;
  EXPECT_NE(check("rs_air").detail.find("payload"), std::string::npos);
  v.cfg.role = VehicleRole::kScout;
  EXPECT_NE(check("rs_air").detail.find("detector"), std::string::npos);
  in.module->last_rx = in.now - 20s;
  EXPECT_NE(check("rs_air").detail.find("silent"), std::string::npos);
}

}  // namespace rs::app
