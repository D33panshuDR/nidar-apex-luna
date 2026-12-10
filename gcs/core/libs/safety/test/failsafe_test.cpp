#include <gtest/gtest.h>

#include "fake_vehicle.hpp"
#include "rs/safety/failsafe.hpp"

namespace rs::safety {
using namespace std::chrono_literals;
using test::FakeVehicle;

class NullPipe final : public comms::ICommsPipeline {
 public:
  Result<comms::MsgHandle> send(comms::PeerId, const mavlink_message_t&, const comms::SendOptions&) override { return 1; }
  comms::Subscription subscribe(comms::MessageFilter, MessageHandler) override { return {}; }
  comms::Subscription on_delivery(DeliveryHandler) override { return {}; }
  comms::Subscription on_link_state(LinkHandler) override { return {}; }
  comms::CompositeLinkState link_state(comms::PeerId) const override { return comms::CompositeLinkState::kIpHealthy; }
  comms::LinkReport link_report(comms::PeerId) const override { return {}; }
  std::chrono::milliseconds expected_rtt(comms::PeerId, comms::MessageClass) const override { return std::chrono::milliseconds(50); }
  bool can_route(comms::PeerId, comms::MessageClass) const override { return true; }
};

class FailsafeTest : public ::testing::Test {
 protected:
  FailsafeTest() {
    pol.geofence.max_alt_m = 60;
    pol.geofence.polygon.vertices = {{-35.361462, 149.163037}, {-35.361462, 149.167437},
                                     {-35.365062, 149.167437}, {-35.365062, 149.163037}};
    auto a = std::make_unique<FakeVehicle>("D1", 11);
    auto b = std::make_unique<FakeVehicle>("D2", 12);
    d1 = a.get();
    d2 = b.get();
    reg.add(std::move(a));
    reg.add(std::move(b));
    sup = std::make_unique<FailsafeSupervisor>(reg, pipe, sched, pol, act, std::make_shared<NullLogger>(), bus);
    sup->add_rule(make_battery_rule(pol.failsafe));
    sup->add_rule(make_geofence_rule(pol.geofence, pol.failsafe));
    sup->add_rule(make_gps_rule(pol.health));
    sup->add_rule(make_link_loss_rule(3.0));
  }
  int events(std::string_view type) {
    int n = 0;
    for (const auto& e : bus.last(500)) n += e.type == type;
    return n;
  }
  ManualScheduler sched;
  NullPipe pipe;
  PolicyConfig pol;
  VehicleSafetyActuator act;
  fleet::FleetRegistry reg;
  FakeVehicle* d1;
  FakeVehicle* d2;
  EventBus bus{std::make_shared<NullLogger>(), 1000};
  std::unique_ptr<FailsafeSupervisor> sup;
};

TEST_F(FailsafeTest, LowBatteryRtlThenCriticalLandEachOnce) {
  d1->fly(20);
  d1->t.battery_pct = 24;
  sup->evaluate();
  sup->evaluate();
  EXPECT_EQ(d1->calls, std::vector<std::string>{"rtl"});
  EXPECT_EQ(d1->ctxs[0].priority, vehicle::Priority::kSafety);
  EXPECT_EQ(d1->ctxs[0].actor, "failsafe");
  d1->t.battery_pct = 10;
  sup->evaluate();
  EXPECT_EQ(d1->calls, (std::vector<std::string>{"rtl", "land"}));
  EXPECT_EQ(sup->level({11}), SafetyAction::kLand);
  EXPECT_TRUE(d2->calls.empty());
  EXPECT_EQ(events("FailsafeTriggered"), 2);
}

TEST_F(FailsafeTest, NeverDowngradesWhileArmedResetsOnDisarm) {
  d1->fly(20);
  d1->t.gps_fix = 1;
  sup->evaluate();
  EXPECT_EQ(sup->level({11}), SafetyAction::kLand);
  d1->t.gps_fix = 3;
  d1->t.battery_pct = 20;  // would be RTL: lower than LAND, ignored
  sup->evaluate();
  EXPECT_EQ(d1->calls, std::vector<std::string>{"land"});
  d1->t.armed = false;
  d1->t.alt_rel_m = 0;
  sup->evaluate();
  EXPECT_EQ(sup->level({11}), SafetyAction::kNone);
}

TEST_F(FailsafeTest, GroundedVehiclesAreLeftAlone) {
  d1->t.battery_pct = 5;
  d1->t.gps_fix = 0;
  sup->evaluate();
  EXPECT_TRUE(d1->calls.empty());
}

TEST_F(FailsafeTest, PoorHdopHoldsGeofenceRtl) {
  d1->fly(20);
  d1->t.hdop = 4.0f;
  d2->fly(20);
  d2->t.lat_deg = -35.30;
  sup->evaluate();
  EXPECT_EQ(d1->calls, std::vector<std::string>{"hold"});
  EXPECT_EQ(d2->calls, std::vector<std::string>{"rtl"});
}

TEST_F(FailsafeTest, InjectionGoesThroughRulesAndExpires) {
  d1->fly(20);
  ASSERT_TRUE(sup->inject("D1", InjectedFailsafe::kBatteryLow, 5s, "dev"));
  sup->evaluate();
  EXPECT_EQ(d1->calls, std::vector<std::string>{"rtl"});
  EXPECT_EQ(events("FailsafeInjected"), 1);
  ASSERT_TRUE(sup->clear("D1", "dev"));
  EXPECT_EQ(sup->level({11}), SafetyAction::kNone);
  sup->evaluate();  // injection cleared with the state
  EXPECT_EQ(d1->calls.size(), 1u);
  ASSERT_TRUE(sup->inject("all", InjectedFailsafe::kGpsLoss, 1s, "dev"));
  sched.advance(2s);
  sup->evaluate();
  EXPECT_EQ(d1->calls.size(), 1u);  // expired before evaluation
  EXPECT_FALSE(sup->inject("D1", InjectedFailsafe::kGpsLoss, 0s, "dev"));
  EXPECT_FALSE(sup->inject("D9", InjectedFailsafe::kGpsLoss, 1s, "dev"));
}

TEST_F(FailsafeTest, InjectedGeofenceDoesNotMakeParkedDroneAirborne) {
  ASSERT_TRUE(sup->inject("D1", InjectedFailsafe::kGeofenceBreach, 5s, "dev"));
  sup->evaluate();
  EXPECT_TRUE(d1->calls.empty());
}

TEST_F(FailsafeTest, LinkLossAlertsOnceWithoutCommanding) {
  d1->fly(20);
  d1->link = comms::CompositeLinkState::kNoLink;
  sup->evaluate();
  sched.advance(4s);
  sup->evaluate();
  sup->evaluate();
  EXPECT_TRUE(d1->calls.empty());
  EXPECT_EQ(events("FailsafeAlert"), 1);
}

TEST_F(FailsafeTest, LinkLossTimerIsPerVehicle) {
  d1->fly(20);
  d2->fly(20);
  d1->link = comms::CompositeLinkState::kNoLink;  // d2 stays healthy and must not reset d1's timer
  sup->evaluate();
  sched.advance(4s);
  sup->evaluate();
  EXPECT_EQ(events("FailsafeAlert"), 1);
}

TEST_F(FailsafeTest, DisabledDoesNothing) {
  sup->set_enabled(false);
  d1->fly(20);
  d1->t.battery_pct = 5;
  sup->evaluate();
  EXPECT_TRUE(d1->calls.empty());
}

}  // namespace rs::safety
