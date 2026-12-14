#include <gtest/gtest.h>

#include "fake_vehicle.hpp"
#include "rs/app/commander.hpp"

namespace rs::app {
using test::FakeVehicle;

class CommanderTest : public ::testing::Test {
 protected:
  CommanderTest() {
    cfg.profile.name = "competition";
    cfg.profile.interventions_need_confirm = true;
    cfg.policy.geofence.max_alt_m = 60;
    cfg.policy.geofence.polygon.vertices = {{-35.361462, 149.163037}, {-35.361462, 149.167437},
                                            {-35.365062, 149.167437}, {-35.365062, 149.163037}};
    auto a = std::make_unique<FakeVehicle>("D1", 11);
    auto b = std::make_unique<FakeVehicle>("D2", 12);
    auto s = std::make_unique<FakeVehicle>("S1", 1, VehicleRole::kScout);
    d1 = a.get();
    d2 = b.get();
    s1 = s.get();
    reg.add(std::move(s));
    reg.add(std::move(a));
    reg.add(std::move(b));
    cmd = std::make_unique<FleetCommander>(reg, cfg, sched, nullptr, nullptr, std::make_shared<NullLogger>(), bus);
  }
  Config cfg;
  ManualScheduler sched;
  fleet::FleetRegistry reg;
  FakeVehicle *d1, *d2, *s1;
  EventBus bus{std::make_shared<NullLogger>(), 1000};
  std::unique_ptr<FleetCommander> cmd;
};

TEST_F(CommanderTest, CompetitionNeedsConfirmationForInterventionsButNotSafety) {
  auto r = cmd->takeoff("D1", 10, {"op", "", false});
  ASSERT_FALSE(r);
  EXPECT_EQ(r.error().code, ErrorCode::kRejectedByPolicy);
  EXPECT_TRUE(d1->calls.empty());
  ASSERT_TRUE(cmd->takeoff("D1", 10, {"op", "", true}));
  ASSERT_TRUE(cmd->rtl("D1", {"op", "", false}));
  EXPECT_EQ(d1->calls, (std::vector<std::string>{"takeoff", "rtl"}));
  EXPECT_EQ(d1->ctxs[1].priority, vehicle::Priority::kSafety);
}

TEST_F(CommanderTest, AllFanOutReturnsSubIdsAndSharedCorrelation) {
  auto r = cmd->hold("all", {"op", "corr-1", false});
  ASSERT_TRUE(r);
  EXPECT_EQ(r->sub_command_ids.size(), 3u);
  EXPECT_EQ(r->correlation_id, "corr-1");
  for (auto* v : {d1, d2, s1}) {
    ASSERT_EQ(v->ctxs.size(), 1u);
    EXPECT_EQ(v->ctxs[0].correlation_id, "corr-1");
  }
  EXPECT_EQ(cmd->hold("delivery", {})->sub_command_ids.size(), 2u);
}

TEST_F(CommanderTest, GotoGuardsFenceAndDeconfliction) {
  const Actor a{"op", "", true};
  EXPECT_EQ(cmd->goto_position("D1", -35.30, 149.165, 20, false, a).error().code, ErrorCode::kOutsideFence);
  d2->fly(20);
  EXPECT_EQ(cmd->goto_position("D1", d2->t.lat_deg, d2->t.lon_deg, 21, false, a).error().code, ErrorCode::kRejectedByPolicy);
  EXPECT_TRUE(cmd->goto_position("D1", d2->t.lat_deg, d2->t.lon_deg, 30, false, a));
  EXPECT_EQ(cmd->goto_position("all", -35.3632, 149.1652, 20, false, a).error().code, ErrorCode::kInvalidArgument);
  EXPECT_EQ(cmd->goto_position("D1", -35.30, 149.165, 20, true, a).error().code, ErrorCode::kDenied);  // bypass needs dev
  cfg.profile.dev_service = true;
  EXPECT_TRUE(cmd->goto_position("D1", -35.30, 149.165, 20, true, a));
}

TEST_F(CommanderTest, SetHomeIsForOneVehicleInsideTheFenceAndNeedsConfirmation) {
  const Actor yes{"op", "", true};
  EXPECT_EQ(cmd->set_home("D1", -35.30, 149.165, yes).error().code, ErrorCode::kOutsideFence);
  EXPECT_EQ(cmd->set_home("all", -35.3632, 149.1652, yes).error().code, ErrorCode::kInvalidArgument);
  EXPECT_EQ(cmd->set_home("D1", -35.3632, 149.1652, {"op", "", false}).error().code, ErrorCode::kRejectedByPolicy);
  EXPECT_TRUE(d1->calls.empty());

  d1->fly(20);
  ASSERT_TRUE(cmd->set_home("D1", -35.3632, 149.1652, yes));
  ASSERT_EQ(d1->homes.size(), 1u);
  EXPECT_DOUBLE_EQ(d1->homes[0].lon_deg, 149.1652);
}

TEST_F(CommanderTest, AbortAndRecallChangeMissionStateAndEmitEvents) {
  ASSERT_TRUE(cmd->abort(false, {}));
  EXPECT_EQ(cmd->mission_state(), MissionState::kAbortedHold);
  ASSERT_TRUE(cmd->abort(true, {}));
  EXPECT_EQ(cmd->mission_state(), MissionState::kLandingAll);
  ASSERT_TRUE(cmd->recall_all({}));
  EXPECT_EQ(cmd->mission_state(), MissionState::kRecalling);
  int aborted = 0;
  for (const auto& e : bus.last(100)) aborted += e.type == "MissionAborted";
  EXPECT_EQ(aborted, 2);
}

TEST_F(CommanderTest, OperationResultEventsCarryCorrelation) {
  d1->next_status = fail(ErrorCode::kDenied, "nope");
  ASSERT_TRUE(cmd->arm("D1", false, {"op", "c-9", true}));
  bool seen = false;
  for (const auto& e : bus.last(100)) {
    if (e.type == "OperationResult" && e.correlation_id == "c-9") {
      seen = true;
      EXPECT_EQ(e.details["ok"], false);
      EXPECT_EQ(e.details["error_code"], "DENIED");
    }
  }
  EXPECT_TRUE(seen);
}

TEST_F(CommanderTest, RawCommandsNeedDevProfileAndUnknownVehicleFails) {
  EXPECT_EQ(cmd->command_long("D1", 183, {}, {"op", "", true}).error().code, ErrorCode::kDenied);
  EXPECT_EQ(cmd->rtl("D7", {}).error().code, ErrorCode::kNotFound);
}

TEST_F(CommanderTest, GotoGroupGivesEachVehicleItsOwnSlotAtItsBand) {
  d1->cfg.band_m = 14;
  d2->cfg.band_m = 17;
  s1->cfg.band_m = 30;

  auto r = cmd->goto_group("all", -35.3632, 149.1652, 0, 10, false, {"op", "g1", true});

  ASSERT_TRUE(r);
  EXPECT_EQ(r->sub_command_ids.size(), 3u);
  ASSERT_EQ(d1->gotos.size(), 1u);
  EXPECT_FLOAT_EQ(d1->gotos[0].alt_rel_m, 14.f);
  EXPECT_FLOAT_EQ(s1->gotos[0].alt_rel_m, 30.f);
  const auto gap = geo::distance_m({d1->gotos[0].lat_deg, d1->gotos[0].lon_deg}, {d2->gotos[0].lat_deg, d2->gotos[0].lon_deg});
  EXPECT_GE(gap, 9.9);
  EXPECT_EQ(d1->ctxs[0].correlation_id, "g1");
}

TEST_F(CommanderTest, GotoGroupSendsNothingWhenOneSlotIsOutsideTheFence) {
  // Centre 2 m inside the west fence edge: the westmost slot of a 3-vehicle ring falls outside.
  auto r = cmd->goto_group("all", -35.3632, 149.163060, 20, 15, false, {"op", "", true});

  ASSERT_FALSE(r);
  EXPECT_EQ(r.error().code, ErrorCode::kOutsideFence);
  EXPECT_TRUE(d1->calls.empty() && d2->calls.empty() && s1->calls.empty());
}

TEST_F(CommanderTest, GotoGroupNeedsConfirmationInCompetition) {
  auto r = cmd->goto_group("delivery", -35.3632, 149.1652, 20, 10, false, {"op", "", false});

  ASSERT_FALSE(r);
  EXPECT_EQ(r.error().code, ErrorCode::kRejectedByPolicy);
}

TEST_F(CommanderTest, RtlAcceptsAVehicleList) {
  auto r = cmd->rtl("S1,D2", {"op", "", false});

  ASSERT_TRUE(r);
  EXPECT_EQ(s1->calls, std::vector<std::string>{"rtl"});
  EXPECT_EQ(d2->calls, std::vector<std::string>{"rtl"});
  EXPECT_TRUE(d1->calls.empty());
}

TEST_F(CommanderTest, TakeoffIsRefusedOutsideTheGeofence) {
  d1->t.lat_deg = 23.2917;  // the field, while the fence is still the simulator's
  d1->t.lon_deg = 77.2735;

  auto r = cmd->takeoff("D1", 10, {"op", "", true});

  ASSERT_FALSE(r);
  EXPECT_EQ(r.error().code, ErrorCode::kOutsideFence);
  EXPECT_TRUE(d1->calls.empty());
  EXPECT_TRUE(cmd->takeoff("D2", 10, {"op", "", true}));
}

TEST_F(CommanderTest, GeofenceChangeNeedsConfirmationAValidFenceAndNobodyFlyingOutsideIt) {
  const GeofencePolicy next{{{{23.2910, 77.2730}, {23.2910, 77.2750}, {23.2930, 77.2750}}}, 45};
  int applied = 0;
  const auto apply = [&] { ++applied; return ok(); };
  const Actor yes{"op", "", true};

  EXPECT_EQ(cmd->set_geofence(next, {"op", "", false}, apply).error().code, ErrorCode::kRejectedByPolicy);
  EXPECT_EQ(cmd->set_geofence({}, yes, apply).error().code, ErrorCode::kInvalidArgument);
  d2->fly(20);
  EXPECT_EQ(cmd->set_geofence(next, yes, apply).error().code, ErrorCode::kConflict);
  EXPECT_EQ(applied, 0);
  d2->t.armed = false;
  EXPECT_TRUE(cmd->set_geofence(next, yes, apply));
  EXPECT_EQ(applied, 1);
  EXPECT_EQ(bus.last(1)[0].type, "GeofenceChanged");
}

TEST_F(CommanderTest, GeofenceUploadIsForDisarmedVehicles) {
  d1->fly(0);
  EXPECT_EQ(cmd->upload_geofence("D1", {"op", "", true}).error().code, ErrorCode::kConflict);

  ASSERT_TRUE(cmd->upload_geofence("D2", {"op", "", true}));

  ASSERT_EQ(d2->fences.size(), 1u);
  EXPECT_EQ(d2->fences[0].vertices.size(), 4u);
}

TEST_F(CommanderTest, ParameterBatchReportsWhatWasWrittenAndWhatWasNot) {
  d1->refuse["B"] = ErrorCode::kDenied;

  ASSERT_TRUE(cmd->set_params("D1", {{"A", 1.f}, {"B", 2.f}, {"C", 3.f}}, {"op", "c1", true}));

  EXPECT_EQ(d1->table.values, (std::map<std::string, float>{{"A", 1}, {"C", 3}}));
  const auto e = bus.last(1).at(0);
  EXPECT_EQ(e.type, "ParamsApplied");
  EXPECT_EQ(e.correlation_id, "c1");
  EXPECT_EQ(e.details["applied"], 2);
  ASSERT_EQ(e.details["failed"].size(), 1u);
  EXPECT_EQ(e.details["failed"][0]["name"], "B");
}

TEST_F(CommanderTest, ParameterBatchStopsWhenTheDroneDoesNotAnswer) {
  for (const auto* n : {"A", "B", "C", "D", "E"}) d1->refuse[n] = ErrorCode::kTimeout;

  ASSERT_TRUE(cmd->set_params("D1", {{"A", 1.f}, {"B", 2.f}, {"C", 3.f}, {"D", 4.f}, {"E", 5.f}}, {"op", "", true}));

  EXPECT_EQ(d1->calls.size(), 3u);
  EXPECT_EQ(bus.last(1).at(0).details["failed"].size(), 5u);
}

TEST_F(CommanderTest, ParameterBatchIsCheckedBeforeAnythingIsWritten) {
  const Actor yes{"op", "", true};
  EXPECT_EQ(cmd->set_params("D1", {{"A", 1.f}}, {"op", "", false}).error().code, ErrorCode::kRejectedByPolicy);
  EXPECT_EQ(cmd->set_params("D1", {}, yes).error().code, ErrorCode::kInvalidArgument);
  EXPECT_EQ(cmd->set_params("D1", {{"A", 1.f}, {"MAV_SYSID", 3.f}}, yes).error().code, ErrorCode::kInvalidArgument);
  EXPECT_EQ(cmd->set_params("D1", {{"A", std::nanf("")}}, yes).error().code, ErrorCode::kInvalidArgument);
  EXPECT_EQ(cmd->set_params("", {{"A", 1.f}}, yes).error().code, ErrorCode::kInvalidArgument);
  EXPECT_EQ(cmd->set_params("D9", {{"A", 1.f}}, yes).error().code, ErrorCode::kNotFound);
  d1->fly(5);
  EXPECT_EQ(cmd->set_params("D1", {{"A", 1.f}}, yes).error().code, ErrorCode::kConflict);
  EXPECT_EQ(cmd->fetch_params("D1", yes).error().code, ErrorCode::kConflict);
  EXPECT_EQ(cmd->reboot("D1", yes).error().code, ErrorCode::kConflict);
  EXPECT_TRUE(d1->calls.empty());
}

TEST_F(CommanderTest, RebootAndFetchReportTheirOutcome) {
  ASSERT_TRUE(cmd->reboot("D1", {"op", "", true}));
  EXPECT_EQ(bus.last(1).at(0).details["op"], "reboot");
  ASSERT_TRUE(cmd->fetch_params("D1", {"op", "", false}));  // a read needs no confirmation
  EXPECT_EQ(bus.last(1).at(0).details["op"], "fetch_params");
  EXPECT_EQ(d1->calls, (std::vector<std::string>{"command_long:246", "fetch_params"}));
}

}  // namespace rs::app
