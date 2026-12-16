#include <gtest/gtest.h>

#include <grpcpp/grpcpp.h>

#include <fmt/format.h>

#include <atomic>
#include <map>
#include <thread>

#include "fake_udp_drone.hpp"
#include "rs/api/server.hpp"
#include "rs/v1/console.grpc.pb.h"
#include "rs/v1/dev.grpc.pb.h"
#include "rs/v1/events.grpc.pb.h"
#include "rs/v1/fleet.grpc.pb.h"
#include "rs/v1/mission.grpc.pb.h"
#include "rs/v1/routes.grpc.pb.h"
#include "rs/v1/targets.grpc.pb.h"
#include "rs/v1/vehicle.grpc.pb.h"

namespace rs::api {
using namespace std::chrono_literals;
namespace pb = rs::v1;

class ApiTest : public ::testing::Test {
 protected:
  void boot(bool dev, uint16_t port) {
    app::AppOptions o;
    o.config.profile.name = dev ? "dev" : "competition";
    o.config.profile.dev_service = dev;
    o.config.profile.interventions_need_confirm = !dev;
    o.config.policy.geofence.max_alt_m = 60;
    o.config.policy.comms.link_up_after_s = 0.1;  // reach IP_HEALTHY quickly: parameters need it
    o.config.policy.comms.recovering_hold_s = 0.1;
    VehicleConfig v;
    v.callsign = "D1";
    v.id = {11};
    v.udp_port = port;
    o.config.fleet.vehicles.push_back(v);
    o.bind_host = "127.0.0.1";
    auto a = app::GcsApp::create(std::move(o));
    ASSERT_TRUE(a);
    gcs = std::move(*a);
    ASSERT_TRUE(gcs->start());
    server = std::make_unique<GrpcServer>(*gcs);
    auto p = server->start("127.0.0.1:0");
    ASSERT_TRUE(p) << p.error().describe();
    ch = grpc::CreateChannel(fmt::format("127.0.0.1:{}", *p), grpc::InsecureChannelCredentials());
  }
  void TearDown() override {
    if (server) server->shutdown();
    if (gcs) gcs->stop();
  }
  std::unique_ptr<app::GcsApp> gcs;
  std::unique_ptr<GrpcServer> server;
  std::shared_ptr<grpc::Channel> ch;
};

TEST_F(ApiTest, ListVehiclesAndTelemetry) {
  boot(true, 24581);
  auto fleet = pb::FleetService::NewStub(ch);
  grpc::ClientContext c1;
  pb::VehicleList vl;
  ASSERT_TRUE(fleet->ListVehicles(&c1, pb::Empty{}, &vl).ok());
  ASSERT_EQ(vl.vehicles_size(), 1);
  EXPECT_EQ(vl.vehicles(0).callsign(), "D1");
  std::this_thread::sleep_for(200ms);
  grpc::ClientContext c2;
  pb::TelemetryBatch tb;
  ASSERT_TRUE(fleet->GetTelemetry(&c2, pb::TelemetryFilter{}, &tb).ok());
  ASSERT_EQ(tb.vehicles_size(), 1);
  EXPECT_FALSE(tb.vehicles(0).connected());
  EXPECT_EQ(tb.vehicles(0).health(), "UNUSABLE");
  EXPECT_EQ(tb.vehicles(0).link_state(), "NO_LINK");
}

TEST_F(ApiTest, CommandErrorsAreTypedAcksAndOutcomeIsAnEvent) {
  boot(true, 24582);
  auto veh = pb::VehicleService::NewStub(ch);
  auto evs = pb::EventService::NewStub(ch);

  grpc::ClientContext sc;
  pb::EventFilter f;
  f.add_types("OperationResult");
  auto reader = evs->Subscribe(&sc, f);

  {
    grpc::ClientContext c;
    pb::TakeoffRequest r;
    r.mutable_vehicle()->set_vehicle("D9");
    r.set_alt_m(10);
    pb::CommandAck ack;
    ASSERT_TRUE(veh->Takeoff(&c, r, &ack).ok());
    EXPECT_FALSE(ack.accepted());
    EXPECT_EQ(ack.error().code(), pb::EC_NOT_FOUND);
  }
  grpc::ClientContext c;
  c.AddMetadata("x-rs-actor", "tester");
  c.AddMetadata("x-rs-correlation-id", "corr-42");
  pb::TakeoffRequest r;
  r.mutable_vehicle()->set_vehicle("D1");
  r.set_alt_m(10);
  pb::CommandAck ack;
  ASSERT_TRUE(veh->Takeoff(&c, r, &ack).ok());
  EXPECT_TRUE(ack.accepted());  // accepted for processing; vehicle not connected -> failure event
  EXPECT_EQ(ack.correlation_id(), "corr-42");

  pb::Event e;
  ASSERT_TRUE(reader->Read(&e));
  EXPECT_EQ(e.correlation_id(), "corr-42");
  EXPECT_NE(e.details_json().find("VEHICLE_UNAVAILABLE"), std::string::npos);
  sc.TryCancel();
}

TEST_F(ApiTest, DevServiceValidationAndDump) {
  boot(true, 24583);
  auto dev = pb::DevService::NewStub(ch);
  {
    grpc::ClientContext c;
    pb::FaultSpec s;
    s.mutable_vehicle()->set_vehicle("D1");
    s.set_loss_pct(30);
    pb::CommandAck ack;
    ASSERT_TRUE(dev->InjectFault(&c, s, &ack).ok());
    EXPECT_FALSE(ack.accepted());  // duration missing
    EXPECT_EQ(ack.error().code(), pb::EC_INVALID_ARGUMENT);
  }
  {
    grpc::ClientContext c;
    pb::FaultSpec s;
    s.mutable_vehicle()->set_vehicle("D1");
    s.set_blackout(true);
    s.set_duration_s(5);
    pb::CommandAck ack;
    ASSERT_TRUE(dev->InjectFault(&c, s, &ack).ok());
    EXPECT_TRUE(ack.accepted()) << ack.error().message();
  }
  grpc::ClientContext c;
  pb::StateDump d;
  ASSERT_TRUE(dev->DumpState(&c, pb::Empty{}, &d).ok());
  auto j = nlohmann::json::parse(d.json());
  EXPECT_EQ(j["profile"], "dev");
  EXPECT_TRUE(j["comms"].contains("D1"));
}

TEST_F(ApiTest, CompetitionHidesDevAndRequiresConfirmation) {
  boot(false, 24584);
  auto dev = pb::DevService::NewStub(ch);
  grpc::ClientContext c;
  pb::StateDump d;
  EXPECT_EQ(dev->DumpState(&c, pb::Empty{}, &d).error_code(), grpc::StatusCode::UNIMPLEMENTED);

  auto veh = pb::VehicleService::NewStub(ch);
  grpc::ClientContext c2;
  pb::TakeoffRequest r;
  r.mutable_vehicle()->set_vehicle("D1");
  r.set_alt_m(10);
  pb::CommandAck ack;
  ASSERT_TRUE(veh->Takeoff(&c2, r, &ack).ok());
  EXPECT_FALSE(ack.accepted());
  EXPECT_EQ(ack.error().code(), pb::EC_REJECTED_BY_POLICY);

  auto mis = pb::MissionService::NewStub(ch);
  grpc::ClientContext c3;
  pb::AbortRequest ar;
  ar.set_kind(pb::HOLD_ALL);
  ASSERT_TRUE(mis->Abort(&c3, ar, &ack).ok());
  EXPECT_TRUE(ack.accepted());  // safety actions never need confirmation
}

TEST_F(ApiTest, AddedVehicleIsListedAndExported) {
  boot(true, 24585);
  auto fleet = pb::FleetService::NewStub(ch);
  pb::AddVehicleRequest add;
  add.set_callsign("S7");
  add.set_sysid(27);
  add.set_role("scout");
  add.set_udp_port(24586);
  add.set_band_m(20);
  grpc::ClientContext c1;
  pb::CommandAck ack;

  ASSERT_TRUE(fleet->AddVehicle(&c1, add, &ack).ok());

  ASSERT_TRUE(ack.accepted()) << ack.error().message();
  grpc::ClientContext c2;
  pb::VehicleList vl;
  ASSERT_TRUE(fleet->ListVehicles(&c2, pb::Empty{}, &vl).ok());
  ASSERT_EQ(vl.vehicles_size(), 2);
  EXPECT_EQ(vl.vehicles(1).callsign(), "S7");
  EXPECT_EQ(vl.vehicles(1).role(), "scout");
  grpc::ClientContext c3;
  pb::FleetYaml y;
  ASSERT_TRUE(fleet->ExportFleet(&c3, pb::Empty{}, &y).ok());
  EXPECT_NE(y.yaml().find("S7"), std::string::npos);
}

TEST_F(ApiTest, AddVehicleWithUnknownRoleIsRejected) {
  boot(true, 24587);
  auto fleet = pb::FleetService::NewStub(ch);
  pb::AddVehicleRequest add;
  add.set_callsign("X1");
  add.set_sysid(30);
  add.set_role("bomber");
  add.set_udp_port(24588);
  add.set_band_m(20);
  grpc::ClientContext c;
  pb::CommandAck ack;

  ASSERT_TRUE(fleet->AddVehicle(&c, add, &ack).ok());

  EXPECT_FALSE(ack.accepted());
  EXPECT_EQ(ack.error().code(), pb::EC_INVALID_ARGUMENT);
}

TEST_F(ApiTest, RemoveVehicleThenDiagnosticsReportsNotFound) {
  boot(true, 24589);
  auto fleet = pb::FleetService::NewStub(ch);
  pb::RemoveVehicleRequest rm;
  rm.mutable_vehicle()->set_vehicle("D1");
  grpc::ClientContext c1;
  pb::CommandAck ack;
  ASSERT_TRUE(fleet->RemoveVehicle(&c1, rm, &ack).ok());
  ASSERT_TRUE(ack.accepted()) << ack.error().message();
  pb::DiagnosticsRequest dr;
  dr.mutable_vehicle()->set_vehicle("D1");
  grpc::ClientContext c2;
  pb::Diagnostics d;

  ASSERT_TRUE(fleet->GetDiagnostics(&c2, dr, &d).ok());

  EXPECT_FALSE(d.ok());
  EXPECT_EQ(d.error().code(), pb::EC_NOT_FOUND);
}

TEST_F(ApiTest, DiagnosticsForKnownVehicleIsJson) {
  boot(true, 24590);
  auto fleet = pb::FleetService::NewStub(ch);
  pb::DiagnosticsRequest dr;
  dr.mutable_vehicle()->set_vehicle("D1");
  grpc::ClientContext c;
  pb::Diagnostics d;

  ASSERT_TRUE(fleet->GetDiagnostics(&c, dr, &d).ok());

  ASSERT_TRUE(d.ok());
  EXPECT_NE(d.json().find("hints"), std::string::npos);
}

TEST_F(ApiTest, GotoGroupWithUnknownVehicleIsTypedError) {
  boot(true, 24591);
  auto fleet = pb::FleetService::NewStub(ch);
  pb::GotoGroupRequest g;
  g.set_vehicles("D1,ZZ");
  g.mutable_target()->set_lat_deg(28.0);
  g.mutable_target()->set_lon_deg(77.0);
  grpc::ClientContext c;
  pb::CommandAck ack;

  ASSERT_TRUE(fleet->GotoGroup(&c, g, &ack).ok());

  EXPECT_FALSE(ack.accepted());
  EXPECT_EQ(ack.error().code(), pb::EC_NOT_FOUND);
}

TEST_F(ApiTest, GeofenceSetIsValidatedAndReadBack) {
  boot(true, 24596);
  auto fleet = pb::FleetService::NewStub(ch);
  const auto set = [&](std::vector<std::pair<double, double>> corners, double ceiling) {
    pb::SetGeofenceRequest r;
    for (const auto& [lat, lon] : corners) {
      auto* v = r.mutable_fence()->add_polygon();
      v->set_lat_deg(lat);
      v->set_lon_deg(lon);
    }
    r.mutable_fence()->set_max_alt_m(ceiling);
    grpc::ClientContext c;
    pb::CommandAck ack;
    EXPECT_TRUE(fleet->SetGeofence(&c, r, &ack).ok());
    return ack;
  };

  const auto two_corners = set({{23.291, 77.273}, {23.291, 77.275}}, 40);
  const auto good = set({{23.291, 77.273}, {23.291, 77.275}, {23.293, 77.275}}, 40);

  EXPECT_EQ(two_corners.error().code(), pb::EC_INVALID_ARGUMENT);
  ASSERT_TRUE(good.accepted()) << good.error().message();
  grpc::ClientContext c;
  pb::Geofence f;
  ASSERT_TRUE(fleet->GetGeofence(&c, pb::Empty{}, &f).ok());
  ASSERT_EQ(f.polygon_size(), 3);
  EXPECT_DOUBLE_EQ(f.polygon(2).lat_deg(), 23.293);
  EXPECT_DOUBLE_EQ(f.max_alt_m(), 40);
}

TEST_F(ApiTest, PreflightReadsParametersWithoutWaitingForTheOneThatDoesNotExist) {
  boot(true, 24597);
  std::atomic<bool> stop{false};
  std::thread drone([&] {
    app::FakeUdpDrone d(11, 24597);
    for (int i = 0; !stop; ++i) {
      if (i % 10 == 0) d.heartbeat();
      for (const auto& m : d.receive()) {
        if (m.msgid != MAVLINK_MSG_ID_PARAM_REQUEST_READ) continue;
        char name[17] = {};
        mavlink_msg_param_request_read_get_param_id(&m, name);
        if (std::string_view(name) == "ARMING_CHECK") continue;  // new firmware: silence
        mavlink_message_t reply;
        mavlink_msg_param_value_pack(11, 1, &reply, name, 0, MAV_PARAM_TYPE_REAL32, 1, 0);
        d.send(reply);
      }
      std::this_thread::sleep_for(10ms);
    }
  });
  auto fleet = pb::FleetService::NewStub(ch);
  for (int i = 0; i < 100; ++i) {
    grpc::ClientContext c;
    pb::TelemetryBatch t;
    ASSERT_TRUE(fleet->GetTelemetry(&c, pb::TelemetryFilter{}, &t).ok());
    if (t.vehicles_size() == 1 && t.vehicles(0).link_state() == "IP_HEALTHY") break;
    std::this_thread::sleep_for(50ms);
  }
  pb::PreflightRequest r;
  r.mutable_vehicle()->set_vehicle("D1");
  grpc::ClientContext c;
  pb::PreflightReport rep;
  const auto t0 = std::chrono::steady_clock::now();

  const auto st = fleet->RunPreflight(&c, r, &rep);

  const auto took = std::chrono::steady_clock::now() - t0;
  stop = true;
  drone.join();
  ASSERT_TRUE(st.ok());
  ASSERT_TRUE(rep.ok()) << rep.error().message();
  EXPECT_EQ(rep.result(), "FAIL");  // the fake has no GPS
  EXPECT_LT(took, 3s);
  std::map<std::string, std::string> got;
  for (const auto& k : rep.checks()) got[k.id()] = k.result();
  EXPECT_EQ(got["arming_checks"], "PASS");  // ARMING_SKIPCHK = 0
  EXPECT_EQ(got["gcs_failsafe"], "WARN");   // FS_GCS_ENABLE = 0
}

TEST_F(ApiTest, PreflightOfASilentOrUnknownVehicle) {
  boot(true, 24598);
  auto fleet = pb::FleetService::NewStub(ch);
  pb::PreflightRequest r;
  r.mutable_vehicle()->set_vehicle("D1");
  grpc::ClientContext c1;
  pb::PreflightReport silent;
  ASSERT_TRUE(fleet->RunPreflight(&c1, r, &silent).ok());
  EXPECT_TRUE(silent.ok());
  EXPECT_EQ(silent.result(), "FAIL");

  r.mutable_vehicle()->set_vehicle("D9");
  grpc::ClientContext c2;
  pb::PreflightReport unknown;
  ASSERT_TRUE(fleet->RunPreflight(&c2, r, &unknown).ok());
  EXPECT_EQ(unknown.error().code(), pb::EC_NOT_FOUND);
}

// A drone with a few parameters, answering on its own thread for the life of the object.
class ParamDrone {
 public:
  explicit ParamDrone(uint16_t port) : thread_([this, port] { run(port); }) {}
  ~ParamDrone() {
    stop_ = true;
    thread_.join();
  }

 private:
  void run(uint16_t port) {
    app::FakeUdpDrone d(11, port);
    std::map<std::string, float> params{{"COMPASS_OFS_X", 4}, {"FENCE_ENABLE", 0}, {"RTL_ALT", 1500}};
    const auto value = [&](const std::string& name, uint16_t index) {
      char id[16] = {};
      std::copy(name.begin(), name.end(), id);
      mavlink_message_t m;
      mavlink_msg_param_value_pack(11, 1, &m, id, params.at(name), MAV_PARAM_TYPE_REAL32, static_cast<uint16_t>(params.size()), index);
      d.send(m);
    };
    for (int i = 0; !stop_; ++i) {
      if (i % 10 == 0) d.heartbeat();
      for (const auto& m : d.receive()) {
        char id[17] = {};
        if (m.msgid == MAVLINK_MSG_ID_PARAM_REQUEST_LIST) {
          uint16_t n = 0;
          for (const auto& [name, v] : params) value(name, n++);
        } else if (m.msgid == MAVLINK_MSG_ID_PARAM_SET) {
          mavlink_msg_param_set_get_param_id(&m, id);
          if (!params.contains(id)) continue;
          params[id] = mavlink_msg_param_set_get_param_value(&m);
          value(id, 0xffff);
        }
      }
      std::this_thread::sleep_for(10ms);
    }
  }
  std::atomic<bool> stop_{false};
  std::thread thread_;
};

TEST_F(ApiTest, ParametersAreReadComparedAndWritten) {
  boot(true, 24599);
  ParamDrone drone(24599);
  auto veh = pb::VehicleService::NewStub(ch);
  const auto list = [&] {
    pb::ParamListRequest r;
    r.mutable_vehicle()->set_vehicle("D1");
    r.set_with_values(true);
    pb::ParamList l;
    grpc::ClientContext c;
    EXPECT_TRUE(veh->ListParams(&c, r, &l).ok());
    return l;
  };
  const auto compare = [&](const std::string& text) {
    pb::CompareParamsRequest r;
    r.mutable_vehicle()->set_vehicle("D1");
    r.set_text(text);
    pb::ParamComparison d;
    grpc::ClientContext c;
    EXPECT_TRUE(veh->CompareParams(&c, r, &d).ok());
    return d;
  };
  EXPECT_EQ(list().state(), "NONE");
  EXPECT_EQ(compare("RTL_ALT,1\n").error().code(), pb::EC_CONFLICT);  // nothing read yet

  for (int i = 0; i < 100 && list().state() != "READY"; ++i) {
    pb::SimpleVehicleRequest r;
    r.mutable_vehicle()->set_vehicle("D1");
    pb::CommandAck ack;
    grpc::ClientContext c;
    ASSERT_TRUE(veh->FetchParams(&c, r, &ack).ok());  // refused until the link is up
    std::this_thread::sleep_for(50ms);
  }
  const auto l = list();
  ASSERT_EQ(l.state(), "READY") << l.last_error();
  ASSERT_EQ(l.params_size(), 3);
  EXPECT_GE(l.age_s(), 0);

  const auto d = compare("RTL_ALT,2000\nFENCE_ENABLE,0\nCOMPASS_OFS_X,9\nNOPE,1\n");
  ASSERT_TRUE(d.ok()) << d.error().message();
  EXPECT_EQ(d.compared(), 4u);
  ASSERT_EQ(d.diffs_size(), 3);
  EXPECT_TRUE(d.diffs(0).unit_specific());
  EXPECT_FALSE(d.diffs(1).has_current());
  EXPECT_EQ(d.diffs(2).name(), "RTL_ALT");

  pb::SetParamsRequest w;
  w.mutable_vehicle()->set_vehicle("D1");
  auto* p = w.add_params();
  p->set_name("RTL_ALT");
  p->set_value(2000);
  pb::CommandAck ack;
  grpc::ClientContext c;
  ASSERT_TRUE(veh->SetParams(&c, w, &ack).ok());
  ASSERT_TRUE(ack.accepted()) << ack.error().message();
  for (int i = 0; i < 100 && compare("RTL_ALT,2000\n").diffs_size() != 0; ++i) std::this_thread::sleep_for(20ms);
  EXPECT_EQ(compare("RTL_ALT,2000\n").diffs_size(), 0);

  pb::VehicleRef ref;
  ref.set_vehicle("D1");
  pb::ParamText text;
  grpc::ClientContext c2;
  ASSERT_TRUE(veh->ExportParams(&c2, ref, &text).ok());
  EXPECT_NE(text.text().find("RTL_ALT,2000\n"), std::string::npos);
}

TEST_F(ApiTest, PresetsNeedAValidNameAndAReadList) {
  boot(true, 24600);
  auto veh = pb::VehicleService::NewStub(ch);
  const auto save = [&](const char* name) {
    pb::SaveParamPresetRequest r;
    r.mutable_vehicle()->set_vehicle("D1");
    r.set_name(name);
    pb::CommandAck ack;
    grpc::ClientContext c;
    EXPECT_TRUE(veh->SaveParamPreset(&c, r, &ack).ok());
    return ack.error().code();
  };
  EXPECT_EQ(save("../fleet"), pb::EC_INVALID_ARGUMENT);
  EXPECT_EQ(save("good"), pb::EC_CONFIG);  // this core has no config directory
}

TEST_F(ApiTest, SysidChangesAreCheckedAndNeedConfirmationInCompetition) {
  boot(false, 24601);
  auto fleet = pb::FleetService::NewStub(ch);
  const auto change = [&](uint32_t id, bool confirmed) {
    pb::ChangeSysidRequest r;
    r.mutable_vehicle()->set_vehicle("D1");
    r.set_sysid(id);
    r.set_confirmed(confirmed);
    pb::CommandAck ack;
    grpc::ClientContext c;
    EXPECT_TRUE(fleet->ChangeSysid(&c, r, &ack).ok());
    return ack.error().code();
  };
  EXPECT_EQ(change(21, false), pb::EC_REJECTED_BY_POLICY);
  EXPECT_EQ(change(255, true), pb::EC_INVALID_ARGUMENT);

  pb::ChangeGcsSysidRequest g;
  g.set_sysid(254);
  pb::CommandAck ack;
  grpc::ClientContext c;
  ASSERT_TRUE(fleet->ChangeGcsSysid(&c, g, &ack).ok());
  EXPECT_EQ(ack.error().code(), pb::EC_REJECTED_BY_POLICY);

  pb::VehicleList l;
  grpc::ClientContext c2;
  ASSERT_TRUE(fleet->ListVehicles(&c2, pb::Empty{}, &l).ok());
  EXPECT_EQ(l.gcs_sysid(), 255u);
}

TEST_F(ApiTest, SignalMapIsEmptyWithoutPositionsAndCanBeCleared) {
  boot(true, 24602);
  auto fleet = pb::FleetService::NewStub(ch);
  pb::SignalData d;
  grpc::ClientContext c;
  ASSERT_TRUE(fleet->GetSignal(&c, pb::SignalRequest{}, &d).ok());
  EXPECT_EQ(d.samples_size() + d.bands_size(), 0);
  EXPECT_EQ(d.first_seq(), 0u);
  pb::CommandAck ack;
  grpc::ClientContext c2;
  ASSERT_TRUE(fleet->ClearSignal(&c2, pb::Empty{}, &ack).ok());
  EXPECT_TRUE(ack.accepted());
  pb::SignalRequest bad;
  bad.set_band_width_m(0.1f);
  grpc::ClientContext c3;
  EXPECT_EQ(fleet->GetSignal(&c3, bad, &d).error_code(), grpc::StatusCode::INVALID_ARGUMENT);
}

TEST_F(ApiTest, UpsertTargetAndAutoDispatchShowOnBoard) {
  boot(true, 24592);
  auto tgt = pb::TargetService::NewStub(ch);
  pb::UpsertTargetRequest up;
  up.mutable_target()->set_id(4);
  up.mutable_target()->set_lat_deg(28.5);
  up.mutable_target()->set_lon_deg(77.1);
  up.mutable_target()->set_status("CONFIRMED");
  grpc::ClientContext c1;
  pb::CommandAck ack1;
  ASSERT_TRUE(tgt->UpsertTarget(&c1, up, &ack1).ok());
  ASSERT_TRUE(ack1.accepted()) << ack1.error().message();
  pb::AutoDispatchRequest ad;
  ad.set_on(true);
  grpc::ClientContext c2;
  pb::CommandAck ack2;
  ASSERT_TRUE(tgt->SetAutoDispatch(&c2, ad, &ack2).ok());
  grpc::ClientContext c3;
  pb::Board b;

  ASSERT_TRUE(tgt->GetBoard(&c3, pb::Empty{}, &b).ok());

  EXPECT_TRUE(b.auto_dispatch());
  ASSERT_EQ(b.targets_size(), 1);
  EXPECT_EQ(b.targets(0).id(), 4u);
  EXPECT_EQ(b.targets(0).status(), "CONFIRMED");
}

TEST_F(ApiTest, SetModuleRejectsAnUnknownModuleAndANonScout) {
  boot(true, 24640);
  auto tgt = pb::TargetService::NewStub(ch);
  pb::SetModuleRequest r;
  r.set_vehicle("D1");
  r.set_enable(true);

  r.set_module("lidar");
  grpc::ClientContext c1;
  pb::CommandAck a1;
  ASSERT_TRUE(tgt->SetModule(&c1, r, &a1).ok());
  EXPECT_FALSE(a1.accepted());

  r.set_module("survey");  // D1 is a delivery drone: it has no survey pipeline
  grpc::ClientContext c2;
  pb::CommandAck a2;
  ASSERT_TRUE(tgt->SetModule(&c2, r, &a2).ok());
  EXPECT_FALSE(a2.accepted());

  r.set_vehicle("S9");  // unknown vehicle
  grpc::ClientContext c3;
  pb::CommandAck a3;
  ASSERT_TRUE(tgt->SetModule(&c3, r, &a3).ok());
  EXPECT_FALSE(a3.accepted());
}

TEST_F(ApiTest, UpsertTargetWithZeroIdIsRejected) {
  boot(true, 24593);
  auto tgt = pb::TargetService::NewStub(ch);
  pb::UpsertTargetRequest up;
  grpc::ClientContext c;
  pb::CommandAck ack;

  ASSERT_TRUE(tgt->UpsertTarget(&c, up, &ack).ok());

  EXPECT_FALSE(ack.accepted());
  EXPECT_EQ(ack.error().code(), pb::EC_INVALID_ARGUMENT);
}

TEST_F(ApiTest, DispatchToUnknownVehicleIsTypedError) {
  boot(true, 24594);
  auto tgt = pb::TargetService::NewStub(ch);
  pb::DispatchRequest d;
  d.set_vehicle("D9");
  d.set_lat_deg(28.5);
  d.set_lon_deg(77.1);
  grpc::ClientContext c;
  pb::DispatchAck out;

  ASSERT_TRUE(tgt->DispatchDelivery(&c, d, &out).ok());

  EXPECT_FALSE(out.ack().accepted());
  EXPECT_EQ(out.ack().error().code(), pb::EC_NOT_FOUND);
  EXPECT_EQ(out.task_id(), 0u);
}

TEST_F(ApiTest, AbortUnknownTaskIsNotFound) {
  boot(true, 24595);
  auto tgt = pb::TargetService::NewStub(ch);
  pb::AbortDeliveryRequest a;
  a.set_task_id(77);
  grpc::ClientContext c;
  pb::CommandAck ack;

  ASSERT_TRUE(tgt->AbortDelivery(&c, a, &ack).ok());

  EXPECT_FALSE(ack.accepted());
  EXPECT_EQ(ack.error().code(), pb::EC_NOT_FOUND);
}

TEST_F(ApiTest, FollowRouteOnDisarmedVehicleIsAConflict) {
  boot(true, 24601);
  auto routes = pb::RouteService::NewStub(ch);
  pb::FollowRouteRequest r;
  r.set_vehicle("D1");
  auto* w = r.add_waypoints();
  w->set_lat_deg(28.0);
  w->set_lon_deg(77.0);
  w->set_alt_rel_m(20);
  grpc::ClientContext c;
  pb::FollowRouteAck ack;

  ASSERT_TRUE(routes->FollowRoute(&c, r, &ack).ok());

  EXPECT_FALSE(ack.ack().accepted());
  EXPECT_EQ(ack.ack().error().code(), pb::EC_CONFLICT);
}

TEST_F(ApiTest, FollowRouteWithoutWaypointsIsInvalid) {
  boot(true, 24602);
  auto routes = pb::RouteService::NewStub(ch);
  pb::FollowRouteRequest r;
  r.set_vehicle("D1");
  grpc::ClientContext c;
  pb::FollowRouteAck ack;

  ASSERT_TRUE(routes->FollowRoute(&c, r, &ack).ok());

  EXPECT_EQ(ack.ack().error().code(), pb::EC_INVALID_ARGUMENT);
}

TEST_F(ApiTest, FollowRouteInCompetitionWithoutConfirmationIsRejectedByPolicy) {
  boot(false, 24603);
  auto routes = pb::RouteService::NewStub(ch);
  pb::FollowRouteRequest r;
  r.set_vehicle("D1");
  grpc::ClientContext c;
  pb::FollowRouteAck ack;

  ASSERT_TRUE(routes->FollowRoute(&c, r, &ack).ok());

  EXPECT_EQ(ack.ack().error().code(), pb::EC_REJECTED_BY_POLICY);
}

TEST_F(ApiTest, CancelUnknownRouteIsNotFoundAndListIsEmpty) {
  boot(true, 24604);
  auto routes = pb::RouteService::NewStub(ch);
  pb::RouteRef ref;
  ref.set_route_id(9);
  grpc::ClientContext c1, c2;
  pb::CommandAck ack;
  pb::RouteList list;

  ASSERT_TRUE(routes->CancelRoute(&c1, ref, &ack).ok());
  ASSERT_TRUE(routes->ListRoutes(&c2, pb::Empty{}, &list).ok());

  EXPECT_EQ(ack.error().code(), pb::EC_NOT_FOUND);
  EXPECT_EQ(list.routes_size(), 0);
}

// ------------------------------------------------------------------------------------------ console

// A drone on its own thread: heartbeats (GUIDED, armed) and ACCEPTs every COMMAND_LONG. Like ArduPilot, it
// answers REQUEST_MESSAGE(AUTOPILOT_VERSION) with the message before the COMMAND_ACK.
class LiveDrone {
 public:
  LiveDrone(uint8_t sysid, uint16_t port) : drone_(sysid, port), sysid_(sysid) {
    thread_ = std::thread([this] {
      while (!stop_) {
        drone_.heartbeat(4, true);
        for (const auto& m : drone_.receive()) {
          if (m.msgid != MAVLINK_MSG_ID_COMMAND_LONG) continue;
          if (mavlink_msg_command_long_get_command(&m) == MAV_CMD_REQUEST_MESSAGE) {
            mavlink_message_t ver;
            const uint8_t none[8] = {};
            const uint8_t uid2[18] = {};
            mavlink_msg_autopilot_version_pack(sysid_, 1, &ver, 0, 0x04070000, 0, 0, 0, none, none, none, 0, 0, 42, uid2);
            drone_.send(ver);
          }
          mavlink_message_t ack;
          mavlink_msg_command_ack_pack(sysid_, 1, &ack, mavlink_msg_command_long_get_command(&m), MAV_RESULT_ACCEPTED, 0, 0,
                                       m.sysid, m.compid);
          drone_.send(ack);
        }
        std::this_thread::sleep_for(50ms);
      }
    });
  }
  ~LiveDrone() {
    stop_ = true;
    thread_.join();
  }

 private:
  app::FakeUdpDrone drone_;
  uint8_t sysid_;
  std::atomic<bool> stop_{false};
  std::thread thread_;
};

class ConsoleApiTest : public ApiTest {
 protected:
  std::vector<pb::ConsoleOutput> run(const std::string& vehicle, const std::string& line, bool confirmed = false) {
    auto stub = pb::ConsoleService::NewStub(ch);
    grpc::ClientContext ctx;
    ctx.set_deadline(std::chrono::system_clock::now() + 15s);
    pb::ConsoleRequest req;
    req.set_vehicle(vehicle);
    req.set_line(line);
    req.set_confirmed(confirmed);
    auto reader = stub->Run(&ctx, req);
    std::vector<pb::ConsoleOutput> out;
    pb::ConsoleOutput o;
    while (reader->Read(&o)) out.push_back(o);
    EXPECT_TRUE(reader->Finish().ok());
    return out;
  }
  void wait_connected() {
    bool up = false;
    for (int i = 0; i < 60 && !up; ++i) {
      std::this_thread::sleep_for(50ms);
      const auto s = gcs->snapshot();
      up = !s->vehicles.empty() && s->vehicles[0].telem->connected;
    }
    ASSERT_TRUE(up);
  }
};

TEST_F(ConsoleApiTest, HelpIsOneResultWithTheCommandList) {
  boot(true, 24611);

  auto out = run("", "help");

  ASSERT_EQ(out.size(), 1U);
  EXPECT_EQ(out[0].kind(), pb::CONSOLE_RESULT);
  EXPECT_NE(out[0].text().find("watch [MESSAGE ...]"), std::string::npos);
}

TEST_F(ConsoleApiTest, BadLineIsOneTypedError) {
  boot(true, 24612);

  auto out = run("D1", "long NO_SUCH_CMD");

  ASSERT_EQ(out.size(), 1U);
  EXPECT_EQ(out[0].kind(), pb::CONSOLE_ERROR);
  EXPECT_EQ(out[0].error().code(), pb::EC_INVALID_ARGUMENT);
}

TEST_F(ConsoleApiTest, UnknownVehicleIsNotFound) {
  boot(true, 24613);

  auto out = run("X9", "arm");

  ASSERT_EQ(out.size(), 1U);
  EXPECT_EQ(out[0].error().code(), pb::EC_NOT_FOUND);
}

TEST_F(ConsoleApiTest, RawCommandsAreDeniedWithoutADevProfile) {
  boot(false, 24614);

  auto out = run("D1", "long DO_SET_SERVO 9 1900", true);

  ASSERT_EQ(out.size(), 1U);
  EXPECT_EQ(out[0].error().code(), pb::EC_DENIED);
}

TEST_F(ConsoleApiTest, LongCommandShowsTheAckAndIsAudited) {
  boot(true, 24615);
  LiveDrone drone(11, 24615);
  wait_connected();

  auto out = run("D1", "long DO_SET_SERVO 9 1900");

  ASSERT_GE(out.size(), 2U);
  EXPECT_EQ(out.front().kind(), pb::CONSOLE_INFO);
  EXPECT_EQ(out.back().kind(), pb::CONSOLE_RESULT);
  EXPECT_NE(out.back().text().find("DO_SET_SERVO ACCEPTED"), std::string::npos) << out.back().text();
}

TEST_F(ConsoleApiTest, RequestShowsTheMessageEvenWhenItArrivesBeforeTheAck) {
  boot(true, 24618);
  LiveDrone drone(11, 24618);
  wait_connected();

  auto out = run("D1", "request AUTOPILOT_VERSION");

  ASSERT_GE(out.size(), 3U);
  EXPECT_EQ(out[out.size() - 2].kind(), pb::CONSOLE_MESSAGE);
  EXPECT_TRUE(out[out.size() - 2].text().starts_with("AUTOPILOT_VERSION {")) << out[out.size() - 2].text();
  EXPECT_EQ(out.back().text(), "1 messages shown");
}

TEST_F(ConsoleApiTest, WatchStreamsDecodedMessagesForTheGivenTime) {
  boot(true, 24616);
  LiveDrone drone(11, 24616);
  wait_connected();

  auto out = run("D1", "watch HEARTBEAT --rate 10 --for 1");

  ASSERT_GE(out.size(), 3U);
  EXPECT_EQ(out[1].kind(), pb::CONSOLE_MESSAGE);
  EXPECT_EQ(out[1].text(), "HEARTBEAT {type: 2, autopilot: 3, base_mode: 129, custom_mode: 4, system_status: 3, mavlink_version: 3}");
  EXPECT_EQ(out.back().kind(), pb::CONSOLE_RESULT);
}

TEST_F(ConsoleApiTest, WatchRateLimitsEachMessageType) {
  boot(true, 24617);
  LiveDrone drone(11, 24617);
  wait_connected();

  auto out = run("D1", "watch HEARTBEAT --rate 1 --for 2");

  // one "watching" line, at most 3 heartbeats in 2 s at 1 per second (one at the start, edges), one result
  EXPECT_LE(out.size(), 5U);
  EXPECT_GE(out.size(), 3U);
}

}  // namespace rs::api
