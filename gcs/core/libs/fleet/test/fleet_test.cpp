#include <gtest/gtest.h>

#include "fake_vehicle.hpp"
#include "rs/fleet/fleet.hpp"

namespace rs::fleet {
using test::FakeVehicle;

GeofencePolicy fence() {
  GeofencePolicy f;
  f.max_alt_m = 60;
  f.polygon.vertices = {{-35.361462, 149.163037}, {-35.361462, 149.167437}, {-35.365062, 149.167437}, {-35.365062, 149.163037}};
  return f;
}

TEST(Geofence, InsideOkOutsideAndCeilingAndMarginRejected) {
  const auto f = fence();
  EXPECT_TRUE(check_geofence({-35.363262, 149.165237}, 20, f, 3));
  EXPECT_EQ(check_geofence({-35.36, 149.165237}, 20, f, 3).error().code, ErrorCode::kOutsideFence);
  EXPECT_EQ(check_geofence({-35.363262, 149.165237}, 61, f, 3).error().code, ErrorCode::kOutsideFence);
  const auto near_edge = geo::offset({-35.361462, 149.165237}, 0, -1);  // 1 m inside the north edge
  EXPECT_FALSE(check_geofence(near_edge, 20, f, 3));
}

TEST(Deconfliction, RejectsTargetsNearAirborneVehiclesOnly) {
  FakeVehicle a("D1", 11), b("D2", 12), c("D3", 13);
  b.fly(20);
  const DeconflictionPolicy p;
  auto view = [](FakeVehicle& v) { return VehicleView{&v.cfg, v.telemetry(), v.link}; };
  std::vector<VehicleView> all{view(a), view(b), view(c)};
  const geo::LatLon here{b.t.lat_deg, b.t.lon_deg};
  EXPECT_EQ(check_deconfliction(view(a), here, 21, all, p).error().code, ErrorCode::kRejectedByPolicy);
  EXPECT_TRUE(check_deconfliction(view(a), here, 26, all, p));                       // vertical separation
  EXPECT_TRUE(check_deconfliction(view(a), geo::offset(here, 10, 0), 20, all, p));   // horizontal separation
  EXPECT_TRUE(check_deconfliction(view(b), here, 20, all, p));                       // itself
  b.t.armed = false;
  all = {view(a), view(b), view(c)};
  EXPECT_TRUE(check_deconfliction(view(a), here, 20, all, p));  // grounded vehicles don't count
}

TEST(Health, ReasonsAccumulateAndWorstWins) {
  FakeVehicle v("S1", 1);
  const HealthPolicy p;
  const TimePoint now = v.t.last_heartbeat;
  EXPECT_EQ(assess_health({&v.cfg, v.telemetry(), v.link}, p, now).level, Health::kOk);
  v.t.hdop = 2.0f;
  v.t.battery_pct = 20;
  auto r = assess_health({&v.cfg, v.telemetry(), v.link}, p, now);
  EXPECT_EQ(r.level, Health::kDegraded);
  EXPECT_EQ(r.reasons.size(), 2u);
  v.t.gps_fix = 1;
  EXPECT_EQ(assess_health({&v.cfg, v.telemetry(), v.link}, p, now).level, Health::kUnusable);
  v.t.connected = false;
  EXPECT_EQ(assess_health({&v.cfg, v.telemetry(), v.link}, p, now).reasons, std::vector<std::string>{"not connected"});
}

TEST(Health, BlockedUplinkMakesAVehicleUnusable) {
  FakeVehicle v("S1", 1);

  const auto r = assess_health({&v.cfg, v.telemetry(), v.link, 0, -1, comms::UplinkState::kBlocked}, {}, v.t.last_heartbeat);

  EXPECT_EQ(r.level, Health::kUnusable);
  EXPECT_EQ(r.reasons, std::vector<std::string>{"commands not reaching the drone"});
}

TEST(Registry, ResolveByCallsignSysidAndGroups) {
  FleetRegistry r;
  r.add(std::make_unique<FakeVehicle>("S1", 1, VehicleRole::kScout));
  r.add(std::make_unique<FakeVehicle>("D1", 11));
  r.add(std::make_unique<FakeVehicle>("D2", 12));
  EXPECT_EQ(r.find("d1")->config().id.sysid, 11);
  EXPECT_EQ(r.find("12")->config().callsign, "D2");
  EXPECT_EQ(r.find("99"), nullptr);
  EXPECT_EQ(r.find("1x"), nullptr);
  EXPECT_EQ(r.resolve("all")->size(), 3u);
  EXPECT_EQ(r.resolve("scouts")->size(), 1u);
  EXPECT_EQ(r.resolve("delivery")->size(), 2u);
  EXPECT_EQ(r.resolve("nope").error().code, ErrorCode::kNotFound);
}

TEST(Registry, ResolvesCommaSeparatedListsWithoutDuplicates) {
  FleetRegistry r;
  r.add(std::make_unique<FakeVehicle>("S1", 1, VehicleRole::kScout));
  r.add(std::make_unique<FakeVehicle>("D1", 11));

  auto list = r.resolve("S1, d1,11");

  ASSERT_TRUE(list);
  EXPECT_EQ(list->size(), 2u);
}

TEST(Registry, CommaListWithUnknownItemFails) {
  FleetRegistry r;
  r.add(std::make_unique<FakeVehicle>("S1", 1, VehicleRole::kScout));

  EXPECT_EQ(r.resolve("S1,X9").error().code, ErrorCode::kNotFound);
  EXPECT_EQ(r.resolve(",").error().code, ErrorCode::kInvalidArgument);
}

TEST(Registry, RetiredVehicleIsHiddenUntilRestored) {
  FleetRegistry r;
  r.add(std::make_unique<FakeVehicle>("D1", 11));
  r.add(std::make_unique<FakeVehicle>("D2", 12));

  ASSERT_TRUE(r.retire(VehicleId{11}));

  EXPECT_EQ(r.find("D1"), nullptr);
  EXPECT_EQ(r.resolve("all")->size(), 1u);
  EXPECT_EQ(r.peers().size(), 1u);
  ASSERT_NE(r.find_retired(VehicleId{11}), nullptr);
  EXPECT_FALSE(r.retire(VehicleId{11}));
  ASSERT_TRUE(r.restore(VehicleId{11}));
  EXPECT_NE(r.find("D1"), nullptr);
  EXPECT_FALSE(r.restore(VehicleId{11}));
}

}  // namespace rs::fleet
