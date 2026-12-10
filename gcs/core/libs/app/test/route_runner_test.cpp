#include <gtest/gtest.h>

#include "fake_vehicle.hpp"
#include "rs/app/commander.hpp"
#include "rs/app/route_runner.hpp"
#include "rs/common/geo.hpp"

namespace rs::app {
using test::FakeVehicle;
using namespace std::chrono_literals;

namespace {
constexpr Waypoint kA{-35.3630, 149.1650, 0, 0};
constexpr Waypoint kB{-35.3635, 149.1655, 25, 0};
}  // namespace

class RouteRunnerTest : public ::testing::Test {
 protected:
  RouteRunnerTest() {
    cfg.profile.name = "competition";
    cfg.profile.interventions_need_confirm = true;
    cfg.policy.geofence.max_alt_m = 60;
    cfg.policy.geofence.polygon.vertices = {{-35.361462, 149.163037}, {-35.361462, 149.167437},
                                            {-35.365062, 149.167437}, {-35.365062, 149.163037}};
    auto s = std::make_unique<FakeVehicle>("S1", 1, VehicleRole::kScout);
    s->cfg.band_m = 20;
    s->t.armed = true;
    s->t.mode = "GUIDED";
    s->t.alt_rel_m = 20;
    s1 = s.get();
    reg.add(std::move(s));
    bus.add_listener([this](const Event& e) { events.push_back(e.type); });
    runner = std::make_unique<RouteRunner>(reg, sched, cfg, std::make_shared<NullLogger>(), bus);
  }

  RouteRequest req(std::vector<Waypoint> w, RouteEnd end = RouteEnd::kHold) const {
    RouteRequest r;
    r.vehicle = "S1";
    r.waypoints = std::move(w);
    r.on_end = end;
    r.actor = "planner";
    return r;
  }
  void put_s1_at(const Waypoint& w, float alt) {
    s1->t.lat_deg = w.lat_deg;
    s1->t.lon_deg = w.lon_deg;
    s1->t.alt_rel_m = alt;
  }
  const RouteRow& row(uint32_t id) const { return runner->routes().at(id); }

  Config cfg;
  ManualScheduler sched;
  fleet::FleetRegistry reg;
  FakeVehicle* s1{nullptr};
  EventBus bus{std::make_shared<NullLogger>(), 1000};
  std::vector<std::string> events;
  std::unique_ptr<RouteRunner> runner;
};

TEST_F(RouteRunnerTest, StartSendsFirstLegAtBandAltitudeWhenAltitudeIsZero) {
  auto id = runner->start(req({kA, kB}));

  ASSERT_TRUE(id) << id.error().describe();
  ASSERT_EQ(s1->gotos.size(), 1u);
  EXPECT_DOUBLE_EQ(s1->gotos[0].lat_deg, kA.lat_deg);
  EXPECT_FLOAT_EQ(s1->gotos[0].alt_rel_m, 20.0f);
  EXPECT_EQ(s1->ctxs[0].correlation_id, "route-" + std::to_string(*id));
  EXPECT_EQ(events, std::vector<std::string>{"RouteStarted"});
}

TEST_F(RouteRunnerTest, EmptyRouteIsInvalid) {
  auto id = runner->start(req({}));

  ASSERT_FALSE(id);
  EXPECT_EQ(id.error().code, ErrorCode::kInvalidArgument);
}

TEST_F(RouteRunnerTest, WaypointOutsideGeofenceIsRejectedAndNothingIsSent) {
  auto id = runner->start(req({kA, {-35.3700, 149.1650, 20, 0}}));

  ASSERT_FALSE(id);
  EXPECT_EQ(id.error().code, ErrorCode::kOutsideFence);
  EXPECT_TRUE(s1->gotos.empty());
}

TEST_F(RouteRunnerTest, WaypointAboveCeilingIsRejected) {
  auto id = runner->start(req({{kA.lat_deg, kA.lon_deg, 80, 0}}));

  ASSERT_FALSE(id);
  EXPECT_EQ(id.error().code, ErrorCode::kOutsideFence);
}

TEST_F(RouteRunnerTest, VehicleNotInGuidedIsAConflict) {
  s1->t.mode = "LOITER";

  auto id = runner->start(req({kA}));

  ASSERT_FALSE(id);
  EXPECT_EQ(id.error().code, ErrorCode::kConflict);
}

TEST_F(RouteRunnerTest, BusyVehicleIsAConflict) {
  runner->set_busy_check([](uint8_t) { return std::string("vehicle has delivery task 3"); });

  auto id = runner->start(req({kA}));

  ASSERT_FALSE(id);
  EXPECT_EQ(id.error().code, ErrorCode::kConflict);
}

TEST_F(RouteRunnerTest, ReachingAWaypointSendsTheNextLeg) {
  auto id = runner->start(req({kA, kB}));
  put_s1_at(kA, 20);

  sched.advance(200ms);

  ASSERT_EQ(s1->gotos.size(), 2u);
  EXPECT_DOUBLE_EQ(s1->gotos[1].lat_deg, kB.lat_deg);
  EXPECT_FLOAT_EQ(s1->gotos[1].alt_rel_m, 25.0f);
  EXPECT_EQ(row(*id).current, 1u);
}

TEST_F(RouteRunnerTest, WaypointIsNotReachedWhileAltitudeIsOff) {
  runner->start(req({kA, kB})).value();
  put_s1_at(kA, 10);

  sched.advance(1s);

  EXPECT_EQ(s1->gotos.size(), 1u);
}

TEST_F(RouteRunnerTest, HoldTimeDelaysTheNextLeg) {
  runner->start(req({{kA.lat_deg, kA.lon_deg, 0, 3}, kB})).value();
  put_s1_at(kA, 20);

  sched.advance(2s);
  const auto before = s1->gotos.size();
  sched.advance(1500ms);

  EXPECT_EQ(before, 1u);
  EXPECT_EQ(s1->gotos.size(), 2u);
}

TEST_F(RouteRunnerTest, LastWaypointWithRtlEndSendsRtlAndCompletes) {
  auto id = runner->start(req({kA}, RouteEnd::kRtl));
  put_s1_at(kA, 20);

  sched.advance(200ms);

  EXPECT_EQ(s1->calls.back(), "rtl");
  EXPECT_EQ(row(*id).state, RouteState::kDone);
  EXPECT_EQ(events.back(), "RouteCompleted");
}

TEST_F(RouteRunnerTest, LeavingGuidedAbortsTheRoute) {
  auto id = runner->start(req({kA, kB}));
  s1->t.mode = "RTL";

  sched.advance(200ms);

  EXPECT_EQ(row(*id).state, RouteState::kAborted);
  EXPECT_EQ(row(*id).reason, "vehicle left GUIDED (now RTL)");
}

TEST_F(RouteRunnerTest, LegTimeoutHoldsTheVehicleAndAborts) {
  auto r = req({kA});
  r.leg_timeout_s = 10;
  auto id = runner->start(std::move(r));

  sched.advance(10200ms);

  EXPECT_EQ(s1->calls.back(), "hold");
  EXPECT_EQ(row(*id).state, RouteState::kAborted);
}

TEST_F(RouteRunnerTest, PauseStopsAtCurrentPositionAndResumeResendsTheLeg) {
  auto id = runner->start(req({kA, kB}));

  ASSERT_TRUE(runner->pause(*id, "op"));
  const auto paused_goto = s1->gotos.back();
  ASSERT_TRUE(runner->resume(*id, "op"));

  EXPECT_DOUBLE_EQ(paused_goto.lat_deg, s1->t.lat_deg);
  EXPECT_DOUBLE_EQ(s1->gotos.back().lat_deg, kA.lat_deg);
  EXPECT_EQ(row(*id).state, RouteState::kActive);
}

TEST_F(RouteRunnerTest, PausingAMovingVehicleTargetsItsStoppingPoint) {
  auto id = runner->start(req({kA, kB}));
  s1->t.vn_mps = 5.0f;  // north at 5 m/s: 5^2 / (2 * 2.5) = 5 m to stop

  ASSERT_TRUE(runner->pause(*id, "op"));

  const auto& g = s1->gotos.back();
  EXPECT_NEAR(geo::distance_m({s1->t.lat_deg, s1->t.lon_deg}, {g.lat_deg, g.lon_deg}), 5.0, 0.05);
  EXPECT_GT(g.lat_deg, s1->t.lat_deg);
}

TEST_F(RouteRunnerTest, PausedVehicleIsHeldWhereItStoppedOnce) {
  auto id = runner->start(req({kA, kB}));
  s1->t.vn_mps = 5.0f;
  ASSERT_TRUE(runner->pause(*id, "op"));
  put_s1_at(kB, 20);  // overshot the estimate and stopped here
  s1->t.vn_mps = 0.0f;

  sched.advance(1s);

  ASSERT_EQ(s1->gotos.size(), 3u);  // first leg, pause estimate, one re-anchor
  EXPECT_DOUBLE_EQ(s1->gotos[2].lat_deg, kB.lat_deg);
  EXPECT_EQ(row(*id).state, RouteState::kPaused);
}

TEST_F(RouteRunnerTest, ResumingAnActiveRouteIsAConflict) {
  auto id = runner->start(req({kA}));

  auto st = runner->resume(*id, "op");

  ASSERT_FALSE(st);
  EXPECT_EQ(st.error().code, ErrorCode::kConflict);
}

TEST_F(RouteRunnerTest, NewRouteReplacesTheOldOne) {
  auto first = runner->start(req({kA}));

  auto second = runner->start(req({kB}));

  ASSERT_TRUE(second);
  EXPECT_EQ(row(*first).state, RouteState::kAborted);
  EXPECT_EQ(runner->route_of(1), second.value());
}

TEST_F(RouteRunnerTest, GotoFailuresAreRetriedThenAbortTheRoute) {
  s1->next_status = fail(ErrorCode::kLinkDown, "link down");
  auto id = runner->start(req({kA}));

  sched.advance(5s);

  EXPECT_EQ(s1->gotos.size(), static_cast<size_t>(RouteRunner::kMaxSendFailures));
  EXPECT_EQ(row(*id).state, RouteState::kAborted);
}

TEST_F(RouteRunnerTest, CancelEndsTheRouteAndCannotBeRepeated) {
  auto id = runner->start(req({kA}));

  ASSERT_TRUE(runner->cancel(*id, "op"));
  auto again = runner->cancel(*id, "op");

  EXPECT_EQ(row(*id).state, RouteState::kAborted);
  ASSERT_FALSE(again);
  EXPECT_EQ(again.error().code, ErrorCode::kConflict);
}

// ------------------------------------------------------------- through FleetCommander

class CommanderRouteTest : public RouteRunnerTest {
 protected:
  CommanderRouteTest() {
    cmd = std::make_unique<FleetCommander>(reg, cfg, sched, nullptr, nullptr, std::make_shared<NullLogger>(), bus);
    cmd->set_routes(runner.get());
  }
  std::unique_ptr<FleetCommander> cmd;
};

TEST_F(CommanderRouteTest, FollowRouteNeedsConfirmationInCompetition) {
  auto id = cmd->follow_route(req({kA}), {"op", "", false});

  ASSERT_FALSE(id);
  EXPECT_EQ(id.error().code, ErrorCode::kRejectedByPolicy);
  EXPECT_TRUE(s1->gotos.empty());
}

TEST_F(CommanderRouteTest, OperatorGotoCancelsTheRunningRoute) {
  auto id = cmd->follow_route(req({kA, kB}), {"op", "", true});
  ASSERT_TRUE(id);

  ASSERT_TRUE(cmd->hold("S1", {"op", "", false}));

  EXPECT_EQ(row(*id).state, RouteState::kAborted);
  EXPECT_EQ(row(*id).reason, "operator hold by op");
}

TEST_F(CommanderRouteTest, PauseRouteIsASafetyActionWithoutConfirmation) {
  auto id = cmd->follow_route(req({kA}), {"op", "", true});

  auto st = cmd->pause_route(*id, {"op", "", false});

  EXPECT_TRUE(st);
}

}  // namespace rs::app
