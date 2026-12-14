#include <gtest/gtest.h>

#include <sstream>

#include "fake_autopilot.hpp"
#include "fake_vehicle.hpp"
#include "rs/app/signal_map.hpp"

namespace rs::app {
using namespace std::chrono_literals;
using test::FakeVehicle;

class SignalMapTest : public ::testing::Test {
 protected:
  SignalMapTest() {
    auto a = std::make_unique<FakeVehicle>("S1", 1, VehicleRole::kScout);
    s1 = a.get();
    reg.add(std::move(a));
    at(0);
    auto out = std::make_unique<std::ostringstream>();
    csv = out.get();
    map = std::make_unique<SignalMap>(pipe, sched, reg, base, [] { return int64_t{1000}; }, std::move(out));
  }
  void at(double north_m) {
    const auto p = geo::offset(base, 0, north_m);
    s1->t.lat_deg = p.lat_deg;
    s1->t.lon_deg = p.lon_deg;
  }
  void rssi(float dbm, const char* name = "WIFI_RSSI") {
    mavlink_message_t m;
    char id[10] = {};
    std::strncpy(id, name, sizeof(id));
    mavlink_msg_named_value_float_pack(1, 191, &m, 0, id, dbm);
    pipe.deliver(m);
  }

  geo::LatLon base{23.29, 77.27};
  ManualScheduler sched;
  vehicle::test::FakePipeline pipe{sched};
  fleet::FleetRegistry reg;
  FakeVehicle* s1;
  std::ostringstream* csv;
  std::unique_ptr<SignalMap> map;
};

TEST_F(SignalMapTest, SamplesAMovingDroneEachSecondWithItsWifiLevel) {
  at(30);
  rssi(-48);
  rssi(7, "OTHER");
  sched.advance(1s);
  at(60);
  sched.advance(1s);

  ASSERT_EQ(map->samples().size(), 2u);
  const auto& s = map->samples()[1];
  EXPECT_EQ(s.callsign, "S1");
  EXPECT_NEAR(s.distance_m, 60, 0.5);
  EXPECT_FLOAT_EQ(s.rssi_dbm.value(), -48);
  EXPECT_TRUE(s.link);
  EXPECT_NE(csv->str().find("1000,S1,23.29"), std::string::npos);
}

TEST_F(SignalMapTest, OldWifiLevelIsNotReused) {
  rssi(-48);
  sched.advance(6s);
  at(20);
  sched.advance(1s);
  EXPECT_FALSE(map->samples().back().rssi_dbm);
}

TEST_F(SignalMapTest, ParkedDroneIsSampledRarely) {
  sched.advance(31s);
  EXPECT_LE(map->samples().size(), 4u);
}

TEST_F(SignalMapTest, LostLinkIsMarkedOnceAtTheLastPosition) {
  at(100);
  sched.advance(1s);
  s1->link = comms::CompositeLinkState::kNoLink;
  sched.advance(20s);

  ASSERT_EQ(map->samples().size(), 2u);
  EXPECT_FALSE(map->samples()[1].link);
  EXPECT_DOUBLE_EQ(map->samples()[1].loss_pct, 100);

  s1->link = comms::CompositeLinkState::kIpHealthy;
  sched.advance(1s);
  EXPECT_TRUE(map->samples().back().link);
}

TEST_F(SignalMapTest, NoPositionNoSample) {
  s1->t.has_position = false;
  sched.advance(5s);
  EXPECT_TRUE(map->samples().empty());
}

TEST(SignalByDistance, AveragesPerRangeAndCountsLosses) {
  std::deque<SignalSample> s(4);
  for (auto& x : s) x.callsign = "S1";
  s[0].distance_m = 10; s[0].rssi_dbm = -40.f; s[0].rtt_ms = 10;
  s[1].distance_m = 20; s[1].rssi_dbm = -50.f; s[1].loss_pct = 4; s[1].rtt_ms = 30;
  s[2].distance_m = 110;
  s[3].distance_m = 120; s[3].link = false; s[3].loss_pct = 100;

  const auto b = signal_by_distance(s, "S1", 50);

  ASSERT_EQ(b.size(), 2u);
  EXPECT_FLOAT_EQ(*b[0].rssi_avg_dbm, -45);
  EXPECT_FLOAT_EQ(*b[0].rssi_min_dbm, -50);
  EXPECT_DOUBLE_EQ(b[0].loss_avg_pct, 2);
  EXPECT_DOUBLE_EQ(b[0].rtt_avg_ms, 20);
  EXPECT_DOUBLE_EQ(b[1].from_m, 100);
  EXPECT_EQ(b[1].samples, 1u);
  EXPECT_EQ(b[1].link_losses, 1u);
  EXPECT_FALSE(b[1].rssi_avg_dbm);
  EXPECT_DOUBLE_EQ(b[1].loss_avg_pct, 0);
  EXPECT_TRUE(signal_by_distance(s, "S2", 50).empty());
}

}  // namespace rs::app
