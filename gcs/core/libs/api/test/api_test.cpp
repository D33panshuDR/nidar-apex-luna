#include <gtest/gtest.h>

#include <grpcpp/grpcpp.h>

#include <fmt/format.h>

#include "rs/api/server.hpp"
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

}  // namespace rs::api
