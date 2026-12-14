// End-to-end over real loopback UDP: a fake drone talks MAVLink to a running GcsApp.
#include <gtest/gtest.h>

#include <asio.hpp>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <thread>

#include "fake_udp_drone.hpp"
#include "rs/app/gcs_app.hpp"

namespace rs::app {
using namespace std::chrono_literals;

Config test_config(const std::string& profile) {
  Config c;
  c.profile.name = profile;
  c.profile.dev_service = true;
  c.profile.interventions_need_confirm = false;
  c.policy.geofence.max_alt_m = 60;
  VehicleConfig v;
  v.callsign = "D1";
  v.id = {11};
  v.udp_port = 24561;
  c.fleet.vehicles.push_back(v);
  return c;
}

TEST(GcsAppE2E, DroneConnectsAndReceivesHeartbeatAndArmCommand) {
  AppOptions o;
  o.config = test_config("dev");
  o.bind_host = "127.0.0.1";
  auto app = GcsApp::create(std::move(o));
  ASSERT_TRUE(app) << app.error().describe();
  ASSERT_TRUE((*app)->start());
  FakeUdpDrone drone(11, 24561);

  bool connected = false;
  for (int i = 0; i < 40 && !connected; ++i) {
    drone.heartbeat();
    std::this_thread::sleep_for(50ms);
    const auto s = (*app)->snapshot();
    connected = !s->vehicles.empty() && s->vehicles[0].telem->connected;
  }
  ASSERT_TRUE(connected);

  auto r = (*app)->call([&] { return (*app)->commander().arm("D1", false, {"test", "", true}); });
  ASSERT_TRUE(r);
  ASSERT_TRUE(*r) << r->error().describe();

  bool got_arm = false, got_gcs_hb = false;
  for (int i = 0; i < 40 && !(got_arm && got_gcs_hb); ++i) {
    std::this_thread::sleep_for(50ms);
    for (const auto& m : drone.receive()) {
      if (m.msgid == MAVLINK_MSG_ID_HEARTBEAT && m.sysid == 255) got_gcs_hb = true;
      if (m.msgid == MAVLINK_MSG_ID_COMMAND_LONG &&
          mavlink_msg_command_long_get_command(&m) == MAV_CMD_COMPONENT_ARM_DISARM) {
        got_arm = true;
        mavlink_message_t ack;
        mavlink_msg_command_ack_pack(11, 1, &ack, MAV_CMD_COMPONENT_ARM_DISARM, MAV_RESULT_ACCEPTED, 0, 0, 255, 190);
        drone.send(ack);
      }
    }
    drone.heartbeat();
  }
  EXPECT_TRUE(got_arm);
  EXPECT_TRUE(got_gcs_hb);

  bool result = false;
  for (int i = 0; i < 20 && !result; ++i) {
    for (const auto& e : (*app)->events().last(200)) {
      if (e.type == "CommandResult" && e.details.value("ok", false)) result = true;
    }
    std::this_thread::sleep_for(50ms);
  }
  EXPECT_TRUE(result);
  auto dump = (*app)->call([&] { return (*app)->dump(); });
  ASSERT_TRUE(dump);
  EXPECT_TRUE((*dump)["comms"].contains("D1"));
  (*app)->stop();
}

TEST(GcsAppE2E, BindConflictIsAStartError) {
  asio::io_context io;
  asio::ip::udp::socket blocker(io, asio::ip::udp::endpoint(asio::ip::make_address("127.0.0.1"), 24571));
  AppOptions o;
  o.config = test_config("dev");
  o.config.fleet.vehicles[0].udp_port = 24571;
  o.bind_host = "127.0.0.1";
  auto app = GcsApp::create(std::move(o));
  ASSERT_TRUE(app);
  auto st = (*app)->start();
  ASSERT_FALSE(st);
  EXPECT_EQ(st.error().code, ErrorCode::kLinkDown);
  EXPECT_NE(st.error().describe().find("cannot bind"), std::string::npos);
}

namespace {
std::unique_ptr<GcsApp> started_app(uint16_t discovery_port = 0) {
  AppOptions o;
  o.config = test_config("dev");
  o.bind_host = "127.0.0.1";
  o.discovery_port = discovery_port;
  auto app = GcsApp::create(std::move(o));
  EXPECT_TRUE(app);
  EXPECT_TRUE((*app)->start());
  return std::move(*app);
}
VehicleConfig d2(uint16_t port = 24562) {
  VehicleConfig v;
  v.callsign = "D2";
  v.id = {12};
  v.udp_port = port;
  v.band_m = 17;
  return v;
}
template <class Pred>
bool eventually(Pred p) {
  for (int i = 0; i < 40; ++i) {
    if (p()) return true;
    std::this_thread::sleep_for(50ms);
  }
  return false;
}
}  // namespace

TEST(GcsAppFleet, AddedVehicleConnectsAndGetsHeartbeats) {
  auto app = started_app();

  auto st = app->call([&] { return app->add_vehicle(d2(), "test"); });

  ASSERT_TRUE(st && *st) << (st ? st->error().describe() : st.error().describe());
  FakeUdpDrone drone(12, 24562);
  EXPECT_TRUE(eventually([&] {
    drone.heartbeat();
    const auto s = app->snapshot();
    return s->vehicles.size() == 2 && s->vehicles[1].telem->connected;
  }));
  EXPECT_TRUE(eventually([&] {
    for (const auto& m : drone.receive()) if (m.msgid == MAVLINK_MSG_ID_HEARTBEAT && m.sysid == 255) return true;
    return false;
  }));
  app->stop();
}

TEST(GcsAppFleet, AddRejectsDuplicatesAndBadFields) {
  auto app = started_app();
  auto dup_port = d2(24561);
  auto bad_sysid = d2();
  bad_sysid.id = {255};

  auto r1 = app->call([&] { return app->add_vehicle(dup_port, "t"); });
  auto r2 = app->call([&] { return app->add_vehicle(bad_sysid, "t"); });

  EXPECT_EQ(r1->error().code, ErrorCode::kConflict);
  EXPECT_EQ(r2->error().code, ErrorCode::kInvalidArgument);
  app->stop();
}

TEST(GcsAppFleet, RemovedVehicleIsGoneAndCanBeRestoredOnlyAsItWas) {
  auto app = started_app();
  ASSERT_TRUE(*app->call([&] { return app->add_vehicle(d2(), "t"); }));

  ASSERT_TRUE(*app->call([&] { return app->remove_vehicle("D2", false, "t"); }));
  auto changed = app->call([&] { return app->add_vehicle(d2(24563), "t"); });
  auto same = app->call([&] { return app->add_vehicle(d2(), "t"); });

  EXPECT_EQ(changed->error().code, ErrorCode::kConflict);
  EXPECT_TRUE(*same);
  auto yaml = app->call([&] { return app->fleet_yaml(); });
  EXPECT_NE(yaml->find("callsign: D2"), std::string::npos);
  app->stop();
}

TEST(GcsAppFleet, ArmedVehicleIsNotRemovedWithoutForce) {
  auto app = started_app();
  FakeUdpDrone drone(11, 24561);
  ASSERT_TRUE(eventually([&] {
    drone.heartbeat(0, true);
    const auto snap = app->snapshot();
    return !snap->vehicles.empty() && snap->vehicles[0].telem->armed;
  }));

  auto r = app->call([&] { return app->remove_vehicle("D1", false, "t"); });
  auto forced = app->call([&] { return app->remove_vehicle("D1", true, "t"); });

  EXPECT_EQ(r->error().code, ErrorCode::kConflict);
  EXPECT_TRUE(*forced);
  app->stop();
}

TEST(GcsAppFleet, DiagnosticsExplainASilentVehicle) {
  auto app = started_app();

  auto d = app->call([&] { return app->diagnostics("D1"); });

  ASSERT_TRUE(d && *d);
  ASSERT_FALSE((**d)["hints"].empty());
  EXPECT_NE((**d)["hints"][0].get<std::string>().find("nothing received"), std::string::npos);
  app->stop();
}

TEST(GcsAppFleet, UnknownDroneOnDiscoveryPortIsListed) {
  auto app = started_app(24599);
  FakeUdpDrone stranger(42, 24599);

  const bool seen = eventually([&] {
    stranger.heartbeat();
    auto l = app->call([&] { return app->discovered(); });
    return l && l->size() == 1 && (*l)[0].sysid == 42;
  });

  EXPECT_TRUE(seen);
  app->stop();
}

TEST(GcsAppGeofence, SavedFenceIsUsedAtOnceAndSurvivesInTheConfig) {
  const auto dir = std::filesystem::temp_directory_path() / "rs_fence_test";
  std::filesystem::create_directories(dir);
  std::ofstream(dir / "policy.yaml") << "# mine\nhealth: {min_sats: 6}\ngeofence: {max_alt_m: 60}\n";
  AppOptions o;
  o.config = test_config("dev");
  o.config.dir = dir;
  o.bind_host = "127.0.0.1";
  auto app = std::move(*GcsApp::create(std::move(o)));
  ASSERT_TRUE(app->start());
  const GeofencePolicy next{{{{23.2910, 77.2730}, {23.2910, 77.2750}, {23.2930, 77.2750}}}, 45};

  auto st = app->call([&] { return app->set_geofence(next, true, {"t", "", true}); });

  ASSERT_TRUE(st && *st) << (*st).error().describe();
  EXPECT_EQ(app->config().policy.geofence.max_alt_m, 45);
  std::ifstream in(dir / "policy.yaml");
  const std::string text{std::istreambuf_iterator<char>(in), {}};
  EXPECT_TRUE(text.starts_with("# mine\nhealth: {min_sats: 6}\ngeofence:\n  max_alt_m: 45\n"));
  EXPECT_FALSE(std::filesystem::exists(dir / "policy.yaml.tmp"));

  std::filesystem::remove_all(dir);  // now it cannot be saved: the fence in use must not change either
  auto failed = app->call([&] { return app->set_geofence({next.polygon, 30}, true, {"t", "", true}); });
  EXPECT_EQ(failed->error().code, ErrorCode::kConfig);
  EXPECT_EQ(app->config().policy.geofence.max_alt_m, 45);
  app->stop();
}

// One drone that really restarts under a new ID: answers parameter traffic and the reboot command on loopback UDP.
class SysidE2E : public ::testing::Test {
 protected:
  void SetUp() override {
    dir = std::filesystem::temp_directory_path() / "rs_sysid_e2e";
    std::filesystem::remove_all(dir);
    std::filesystem::create_directories(dir);
    std::ofstream(dir / "fleet.yaml") << "gcs: {sysid: 255}\nvehicles:\n  - {callsign: D1, sysid: 11}  # ours\n";
    AppOptions o;
    o.config = test_config("dev");
    o.config.dir = dir;
    o.config.policy.comms.link_up_after_s = 0.1;
    o.config.policy.comms.recovering_hold_s = 0.1;
    o.bind_host = "127.0.0.1";
    auto a = GcsApp::create(std::move(o));
    ASSERT_TRUE(a);
    app = std::move(*a);
    app->events().add_listener([this](const Event& e) {
      const std::lock_guard l(m);
      events.push_back(e);
    });
    ASSERT_TRUE(app->start());
  }
  void TearDown() override {
    if (app) app->stop();
    std::filesystem::remove_all(dir);
  }
  // Runs the drone until `until` holds, for at most ~6 s.
  bool fly(const std::function<bool()>& until) {
    for (int i = 0; i < 120; ++i) {
      FakeUdpDrone& d = renamed ? second : first;
      d.heartbeat();
      for (const auto& msg : d.receive()) answer(msg);
      std::this_thread::sleep_for(50ms);
      if (until()) return true;
    }
    return false;
  }
  void answer(const mavlink_message_t& in) {
    mavlink_message_t out;
    std::string name;
    if (in.msgid == MAVLINK_MSG_ID_PARAM_SET) {
      mavlink_param_set_t p;
      mavlink_msg_param_set_decode(&in, &p);
      name.assign(p.param_id, strnlen(p.param_id, 16));
      params[name] = p.param_value;
      if (live_switch) renamed = params["MAV_SYSID"] == 21;
    } else if (in.msgid == MAVLINK_MSG_ID_PARAM_REQUEST_READ) {
      mavlink_param_request_read_t p;
      mavlink_msg_param_request_read_decode(&in, &p);
      name.assign(p.param_id, strnlen(p.param_id, 16));
    } else if (in.msgid == MAVLINK_MSG_ID_COMMAND_LONG) {
      const auto cmd = mavlink_msg_command_long_get_command(&in);
      FakeUdpDrone& d = renamed ? second : first;
      if (cmd == MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN) ++restarts;
      mavlink_msg_command_ack_pack(renamed ? 21 : 11, 1, &out, cmd, MAV_RESULT_ACCEPTED, 0, 0, 255, 190);
      d.send(out);
      if (cmd == MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN) renamed = params["MAV_SYSID"] == 21;
      return;
    }
    if (!params.contains(name)) return;
    FakeUdpDrone& d = renamed ? second : first;  // a live switch confirms its own write with the new ID
    const uint8_t id = renamed ? 21 : 11;
    char pid[16] = {};
    std::copy(name.begin(), name.end(), pid);
    mavlink_msg_param_value_pack(id, 1, &out, pid, params[name], MAV_PARAM_TYPE_REAL32, 2, 0xffff);
    d.send(out);
  }
  bool ip_up() {
    const auto s = app->snapshot();
    return !s->vehicles.empty() && s->vehicles[0].telem->connected &&
           (s->vehicles[0].link == comms::CompositeLinkState::kIpHealthy || s->vehicles[0].link == comms::CompositeLinkState::kIpDegraded);
  }
  bool seen(std::string_view type) {
    const std::lock_guard l(m);
    return std::ranges::any_of(events, [&](const Event& e) { return e.type == type; });
  }
  std::string fleet_file() {
    std::ifstream in(dir / "fleet.yaml");
    return {std::istreambuf_iterator<char>(in), {}};
  }

  std::filesystem::path dir;
  std::unique_ptr<GcsApp> app;
  FakeUdpDrone first{11, 24561}, second{21, 24561};
  bool renamed{false};
  bool live_switch{false};  // ArduPilot 4.7+: no restart needed
  int restarts{0};
  std::map<std::string, float> params{{"MAV_SYSID", 11}, {"MAV_GCS_SYSID", 255}};
  std::mutex m;
  std::vector<Event> events;
};

TEST_F(SysidE2E, DroneChangesIdAndTheFleetAndFileFollow) {
  ASSERT_TRUE(fly([&] { return ip_up(); }));

  auto r = app->call([&] { return app->change_sysid("D1", 21, true, {"test", "", true}); });
  ASSERT_TRUE(r && *r) << (r ? r->error().describe() : r.error().describe());
  ASSERT_TRUE(fly([&] { return seen("SysidChanged"); }));

  // Telemetry and commands work under the new ID, on the same port.
  EXPECT_TRUE(fly([&] { return app->snapshot()->vehicles.at(0).sysid == 21 && ip_up(); }));
  EXPECT_NE(fleet_file().find("{callsign: D1, sysid: 21}  # ours"), std::string::npos);
  const auto param = app->call([&] {
    auto p = std::make_shared<std::promise<bool>>();
    app->commander().get_param("21", "MAV_SYSID", [p](const Result<float>& v) { p->set_value(v.has_value()); });
    return p;
  });
  ASSERT_TRUE(param);
  auto got = (*param)->get_future();
  EXPECT_TRUE(fly([&] { return got.wait_for(0s) == std::future_status::ready; }));
  EXPECT_TRUE(got.get());
}

TEST_F(SysidE2E, DroneThatSwitchesWhenWrittenIsFollowed) {
  live_switch = true;
  ASSERT_TRUE(fly([&] { return ip_up(); }));

  ASSERT_TRUE(*app->call([&] { return app->change_sysid("D1", 21, true, {"test", "", true}); }));

  ASSERT_TRUE(fly([&] { return seen("SysidChanged"); }));
  EXPECT_TRUE(fly([&] { return app->snapshot()->vehicles.at(0).sysid == 21 && ip_up(); }));
  EXPECT_EQ(restarts, 0);
}

TEST_F(SysidE2E, IdsInUseAreRefused) {
  VehicleConfig other;
  other.callsign = "D2";
  other.id = {12};
  other.udp_port = 24562;
  other.band_m = 20;
  ASSERT_TRUE(*app->call([&] { return app->add_vehicle(other, "test"); }));
  const auto code = [&](uint32_t id) { return app->call([&] { return app->change_sysid("D1", id, false, {"test", "", true}); })->error().code; };
  EXPECT_EQ(code(12), ErrorCode::kConflict);
  EXPECT_EQ(code(255), ErrorCode::kInvalidArgument);
  EXPECT_EQ(code(0), ErrorCode::kInvalidArgument);
  EXPECT_EQ(code(300), ErrorCode::kInvalidArgument);
  EXPECT_EQ(code(11), ErrorCode::kInvalidArgument);
  ASSERT_TRUE(*app->call([&] { return app->remove_vehicle("D2", false, "test"); }));
  EXPECT_EQ(code(12), ErrorCode::kConflict);
}

TEST_F(SysidE2E, GcsIdGoesToTheDroneAndTheFile) {
  ASSERT_TRUE(fly([&] { return ip_up(); }));
  EXPECT_EQ(app->call([&] { return app->change_gcs_sysid(11, {"test", "", true}); })->error().code, ErrorCode::kConflict);

  ASSERT_TRUE(*app->call([&] { return app->change_gcs_sysid(254, {"test", "", true}); }));
  ASSERT_TRUE(fly([&] { return seen("GcsSysidSaved"); }));

  EXPECT_FLOAT_EQ(params["MAV_GCS_SYSID"], 254);
  EXPECT_TRUE(fleet_file().starts_with("gcs: {sysid: 254}\n"));
}

}  // namespace rs::app
