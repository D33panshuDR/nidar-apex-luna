#include "rs/api/server.hpp"

#include <grpcpp/ext/proto_server_reflection_plugin.h>
#include <grpcpp/grpcpp.h>

#include <algorithm>
#include <condition_variable>
#include <deque>
#include <map>
#include <mutex>

#include <fmt/format.h>

#include "rs/app/console.hpp"
#include "rs/mavlink/util.hpp"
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
using grpc::ServerContext;
using grpc::Status;

static_assert(static_cast<int>(ErrorCode::kConfig) == pb::EC_CONFIG, "ErrorCode must match rs.v1.ErrorCode");
static_assert(static_cast<int>(ErrorCode::kNoRoute) == pb::EC_NO_ROUTE, "ErrorCode must match rs.v1.ErrorCode");

namespace {

std::string meta(const ServerContext* ctx, const char* key, std::string def = {}) {
  const auto& m = ctx->client_metadata();
  auto it = m.find(key);
  return it == m.end() ? def : std::string(it->second.data(), it->second.size());
}

app::Actor actor(const ServerContext* ctx, bool confirmed) {
  return {meta(ctx, "x-rs-actor", "operator"), meta(ctx, "x-rs-correlation-id"), confirmed};
}

void fill_error(pb::ErrorInfo* out, const Error& e, const std::string& corr = {}) {
  out->set_code(static_cast<pb::ErrorCode>(static_cast<int>(e.code)));
  out->set_message(e.message);
  for (const auto& [k, v] : e.context) (*out->mutable_context())[k] = v;
  if (e.cause) (*out->mutable_context())["cause"] = e.cause->describe();
  out->set_correlation_id(corr);
}

// Converts the executor result into a CommandAck. Business errors are *not* gRPC errors: the RPC succeeds
// with accepted=false and a typed ErrorInfo, so clients get the same shape either way.
Status to_ack(const Result<Result<app::Accepted>>& r, pb::CommandAck* ack, const std::string& corr) {
  if (!r) {
    ack->set_accepted(false);
    fill_error(ack->mutable_error(), r.error(), corr);
    return Status::OK;
  }
  if (!*r) {
    ack->set_accepted(false);
    fill_error(ack->mutable_error(), r->error(), corr);
    return Status::OK;
  }
  ack->set_accepted(true);
  ack->set_command_id((*r)->command_id);
  ack->set_correlation_id((*r)->correlation_id);
  for (const auto& s : (*r)->sub_command_ids) ack->add_sub_command_ids(s);
  return Status::OK;
}

Status ack_status(const rs::Status& st, pb::CommandAck* ack) {
  ack->set_accepted(st.has_value());
  if (!st) fill_error(ack->mutable_error(), st.error());
  return Status::OK;
}

// An executor hop that returns a Status: either can fail.
rs::Status flat(const Result<rs::Status>& r) {
  if (!r) return fail(r.error());
  return *r;
}

void fill_telemetry(const app::VehicleRow& r, pb::Telemetry* t) {
  const auto& v = *r.telem;
  t->set_callsign(r.callsign);
  t->set_sysid(r.sysid);
  t->set_connected(v.connected);
  t->set_link_state(std::string(comms::to_string(r.link)));
  t->set_mode(v.mode);
  t->set_armed(v.armed);
  t->set_lat_deg(v.lat_deg);
  t->set_lon_deg(v.lon_deg);
  t->set_alt_rel_m(v.alt_rel_m);
  t->set_alt_amsl_m(v.alt_amsl_m);
  t->set_heading_deg(v.heading_deg);
  t->set_groundspeed_mps(v.groundspeed_mps);
  t->set_climb_mps(v.climb_mps);
  t->set_battery_v(v.battery_v);
  t->set_battery_pct(v.battery_pct);
  t->set_gps_fix(v.gps_fix);
  t->set_sats(v.sats);
  t->set_hdop(v.hdop);
  t->set_ekf_ok(v.ekf_ok);
  t->set_health(std::string(fleet::to_string(r.health.level)));
  for (const auto& why : r.health.reasons) t->add_health_reasons(why);
  t->set_heartbeat_age_ms(r.heartbeat_age_s < 0 ? -1 : static_cast<int64_t>(r.heartbeat_age_s * 1000));
  t->set_link_loss_pct(static_cast<float>(r.loss_pct));
  t->set_rtt_ms(static_cast<float>(r.rtt_ms));
  t->set_last_statustext(v.last_statustext);
  t->set_safety_action(std::string(safety::to_string(r.safety)));
  t->set_home_set(v.home_set);
  t->set_home_lat_deg(v.home_lat_deg);
  t->set_home_lon_deg(v.home_lon_deg);
  t->set_band_m(static_cast<float>(r.band_m));
  t->set_role(std::string(to_string(r.role)));
  t->set_rx_msgs(static_cast<int64_t>(v.rx_msgs));
  t->set_uplink_state(std::string(comms::to_string(r.uplink)));
}

bool wanted(const google::protobuf::RepeatedPtrField<std::string>& filter, const std::string& callsign) {
  if (filter.empty()) return true;
  for (const auto& f : filter) {
    if (f == "all" || f == callsign) return true;
  }
  return false;
}

void fill_event(const Event& e, pb::Event* out) {
  out->set_seq(e.seq);
  out->set_ts_unix_ms(e.ts_unix_ms);
  out->set_type(e.type);
  out->set_severity(static_cast<pb::Severity>(static_cast<int>(e.severity)));
  out->set_vehicle(e.vehicle);
  out->set_correlation_id(e.correlation_id);
  out->set_command_id(e.command_id);
  out->set_actor(e.actor);
  out->set_message(e.message);
  out->set_details_json(e.details.dump());
}

// Boundary validation of the proto shape; GcsApp::add_vehicle validates the values (ranges, uniqueness).
Result<VehicleConfig> to_config(const pb::AddVehicleRequest& r) {
  auto bad = [](std::string what) { return fail(make_error(ErrorCode::kInvalidArgument, std::move(what))); };
  if (r.sysid() > 255) return bad("sysid must be 1..254");
  if (r.udp_port() > 65535) return bad("udp_port must be 1024..65535");
  auto role = parse_role(r.role().empty() ? "delivery" : r.role());
  if (!role) return bad("role must be scout or delivery");
  VehicleConfig v;
  v.callsign = r.callsign();
  v.id = {static_cast<uint8_t>(r.sysid())};
  v.role = *role;
  v.udp_port = static_cast<uint16_t>(r.udp_port());
  v.udp_remote = r.udp_remote();
  v.band_m = r.band_m();
  for (const auto& k : r.kits()) {
    if (k.slot() > 255 || k.servo_channel() > 255 || k.release_pwm() > 65535 || k.locked_pwm() > 65535) {
      return bad("kit slot fields out of range");
    }
    KitSlotConfig ks;
    ks.slot = static_cast<uint8_t>(k.slot());
    ks.servo_channel = static_cast<uint8_t>(k.servo_channel());
    if (k.release_pwm() != 0) ks.release_pwm = static_cast<uint16_t>(k.release_pwm());
    if (k.locked_pwm() != 0) ks.locked_pwm = static_cast<uint16_t>(k.locked_pwm());
    v.kits.push_back(ks);
  }
  return v;
}

}  // namespace

// ------------------------------------------------------------------------------------------ services
class VehicleSvc final : public pb::VehicleService::Service {
 public:
  explicit VehicleSvc(app::GcsApp& a) : app_(a) {}

  template <class F>
  Status run(ServerContext* ctx, pb::CommandAck* ack, bool confirmed, F f) {
    const auto a = actor(ctx, confirmed);
    auto r = app_.call([&, a] { return f(app_.commander(), a); });
    return to_ack(r, ack, a.correlation_id);
  }

  Status Arm(ServerContext* c, const pb::ArmRequest* r, pb::CommandAck* ack) override {
    return run(c, ack, r->confirmed(), [&](app::FleetCommander& fc, const app::Actor& a) { return fc.arm(r->vehicle().vehicle(), r->force(), a); });
  }
  Status Disarm(ServerContext* c, const pb::ArmRequest* r, pb::CommandAck* ack) override {
    return run(c, ack, r->confirmed(), [&](app::FleetCommander& fc, const app::Actor& a) { return fc.disarm(r->vehicle().vehicle(), r->force(), a); });
  }
  Status SetMode(ServerContext* c, const pb::SetModeRequest* r, pb::CommandAck* ack) override {
    return run(c, ack, r->confirmed(), [&](app::FleetCommander& fc, const app::Actor& a) { return fc.set_mode(r->vehicle().vehicle(), r->mode(), a); });
  }
  Status Takeoff(ServerContext* c, const pb::TakeoffRequest* r, pb::CommandAck* ack) override {
    return run(c, ack, r->confirmed(), [&](app::FleetCommander& fc, const app::Actor& a) { return fc.takeoff(r->vehicle().vehicle(), r->alt_m(), a); });
  }
  Status GotoPosition(ServerContext* c, const pb::GotoRequest* r, pb::CommandAck* ack) override {
    if (r->target().frame() == pb::ALT_AMSL) {
      ack->set_accepted(false);
      fill_error(ack->mutable_error(), make_error(ErrorCode::kNotImplemented, "AMSL targets: use ALT_REL_HOME in P1"));
      return Status::OK;
    }
    return run(c, ack, r->confirmed(), [&](app::FleetCommander& fc, const app::Actor& a) {
      return fc.goto_position(r->vehicle().vehicle(), r->target().lat_deg(), r->target().lon_deg(), r->target().alt_m(),
                              r->bypass_checks(), a);
    });
  }
  Status SetHome(ServerContext* c, const pb::SetHomeRequest* r, pb::CommandAck* ack) override {
    return run(c, ack, r->confirmed(), [&](app::FleetCommander& fc, const app::Actor& a) {
      return fc.set_home(r->vehicle().vehicle(), r->lat_deg(), r->lon_deg(), a);
    });
  }
  Status Hold(ServerContext* c, const pb::SimpleVehicleRequest* r, pb::CommandAck* ack) override {
    return run(c, ack, r->confirmed(), [&](app::FleetCommander& fc, const app::Actor& a) { return fc.hold(r->vehicle().vehicle(), a); });
  }
  Status ReturnToLaunch(ServerContext* c, const pb::SimpleVehicleRequest* r, pb::CommandAck* ack) override {
    return run(c, ack, r->confirmed(), [&](app::FleetCommander& fc, const app::Actor& a) { return fc.rtl(r->vehicle().vehicle(), a); });
  }
  Status Land(ServerContext* c, const pb::SimpleVehicleRequest* r, pb::CommandAck* ack) override {
    return run(c, ack, r->confirmed(), [&](app::FleetCommander& fc, const app::Actor& a) { return fc.land(r->vehicle().vehicle(), a); });
  }
  Status SetServo(ServerContext* c, const pb::ServoRequest* r, pb::CommandAck* ack) override {
    if (r->channel() > 255 || r->pwm() > 65535) {
      ack->set_accepted(false);
      fill_error(ack->mutable_error(), make_error(ErrorCode::kInvalidArgument, "channel/pwm out of range"));
      return Status::OK;
    }
    return run(c, ack, r->confirmed(), [&](app::FleetCommander& fc, const app::Actor& a) {
      return fc.set_servo(r->vehicle().vehicle(), static_cast<uint8_t>(r->channel()), static_cast<uint16_t>(r->pwm()), a);
    });
  }
  Status SetParam(ServerContext* c, const pb::SetParamRequest* r, pb::CommandAck* ack) override {
    return run(c, ack, r->confirmed(), [&](app::FleetCommander& fc, const app::Actor& a) {
      return fc.set_param(r->vehicle().vehicle(), r->name(), static_cast<float>(r->value()), a);
    });
  }
  Status GetParam(ServerContext*, const pb::ParamRequest* r, pb::ParamValue* out) override {
    // Waits for the vehicle, but on this RPC thread only (the executor is never blocked).
    auto prom = std::make_shared<std::promise<Result<float>>>();
    auto fut = prom->get_future();
    auto posted = app_.call([&, prom] {
      app_.commander().get_param(r->vehicle().vehicle(), r->name(), [prom](Result<float> v) { prom->set_value(std::move(v)); });
    });
    out->set_name(r->name());
    if (!posted) {
      fill_error(out->mutable_error(), posted.error());
      return Status::OK;
    }
    if (fut.wait_for(8s) != std::future_status::ready) {
      fill_error(out->mutable_error(), make_error(ErrorCode::kTimeout, "parameter read timed out"));
      return Status::OK;
    }
    auto v = fut.get();
    if (!v) {
      fill_error(out->mutable_error(), v.error());
      return Status::OK;
    }
    out->set_ok(true);
    out->set_value(*v);
    return Status::OK;
  }
  Status FetchParams(ServerContext* c, const pb::SimpleVehicleRequest* r, pb::CommandAck* ack) override {
    return run(c, ack, r->confirmed(), [&](app::FleetCommander& fc, const app::Actor& a) { return fc.fetch_params(r->vehicle().vehicle(), a); });
  }
  Status Reboot(ServerContext* c, const pb::SimpleVehicleRequest* r, pb::CommandAck* ack) override {
    return run(c, ack, r->confirmed(), [&](app::FleetCommander& fc, const app::Actor& a) { return fc.reboot(r->vehicle().vehicle(), a); });
  }
  Status SetParams(ServerContext* c, const pb::SetParamsRequest* r, pb::CommandAck* ack) override {
    std::vector<std::pair<std::string, float>> values;
    for (const auto& p : r->params()) values.emplace_back(p.name(), p.value());
    return run(c, ack, r->confirmed(), [&](app::FleetCommander& fc, const app::Actor& a) { return fc.set_params(r->vehicle().vehicle(), values, a); });
  }
  Status ListParams(ServerContext*, const pb::ParamListRequest* r, pb::ParamList* out) override {
    const auto table = app_.call([&]() -> std::optional<vehicle::ParamTable> {
      const auto* v = app_.fleet().find(r->vehicle().vehicle());
      return v ? std::optional(v->params()) : std::nullopt;
    });
    if (!table || !*table) {
      fill_error(out->mutable_error(), table ? make_error(ErrorCode::kNotFound, "unknown vehicle").with("vehicle", r->vehicle().vehicle()) : table.error());
      return Status::OK;
    }
    using State = vehicle::ParamTable::State;
    const auto& t = **table;
    out->set_ok(true);
    out->set_state(t.state == State::kNone ? "NONE" : t.state == State::kLoading ? "LOADING" : "READY");
    out->set_received(static_cast<uint32_t>(t.received));
    out->set_expected(static_cast<uint32_t>(t.expected));
    out->set_age_s(t.read_at == TimePoint{} ? -1 : std::chrono::duration<double>(std::chrono::steady_clock::now() - t.read_at).count());
    out->set_last_error(t.error);
    if (r->with_values()) {
      for (const auto& [name, value] : t.values) {
        auto* p = out->add_params();
        p->set_name(name);
        p->set_value(value);
      }
    }
    return Status::OK;
  }
  Status CompareParams(ServerContext*, const pb::CompareParamsRequest* r, pb::ParamComparison* out) override {
    const bool preset = r->has_preset();
    const auto d = app_.call([&] { return app_.compare_params(r->vehicle().vehicle(), preset ? r->preset() : r->text(), preset); });
    if (!d || !*d) {
      fill_error(out->mutable_error(), d ? d->error() : d.error());
      return Status::OK;
    }
    out->set_ok(true);
    out->set_compared(static_cast<uint32_t>((*d)->second));
    for (const auto& x : (*d)->first) {
      auto* o = out->add_diffs();
      o->set_name(x.name);
      if (x.current) o->set_current(*x.current);
      o->set_wanted(x.wanted);
      o->set_unit_specific(x.unit_specific);
    }
    return Status::OK;
  }
  Status ExportParams(ServerContext*, const pb::VehicleRef* r, pb::ParamText* out) override {
    auto t = app_.call([&] { return app_.export_params(r->vehicle()); });
    if (!t || !*t) {
      fill_error(out->mutable_error(), t ? t->error() : t.error());
      return Status::OK;
    }
    out->set_ok(true);
    out->set_text(std::move(**t));
    return Status::OK;
  }
  Status ListParamPresets(ServerContext*, const pb::Empty*, pb::ParamPresetList* out) override {
    const auto names = app_.call([&] { return app_.param_presets(); });
    if (!names) return {grpc::StatusCode::UNAVAILABLE, names.error().describe()};
    for (const auto& n : *names) out->add_names(n);
    return Status::OK;
  }
  Status SaveParamPreset(ServerContext* c, const pb::SaveParamPresetRequest* r, pb::CommandAck* ack) override {
    const auto a = actor(c, true);
    return ack_status(flat(app_.call([&] { return app_.save_param_preset(r->vehicle().vehicle(), r->name(), r->overwrite(), a); })), ack);
  }

 private:
  app::GcsApp& app_;
};

class FleetSvc final : public pb::FleetService::Service {
 public:
  explicit FleetSvc(app::GcsApp& a) : app_(a) {}
  Status ListVehicles(ServerContext*, const pb::Empty*, pb::VehicleList* out) override {
    // From the live registry (not the startup config) so runtime-added vehicles are listed.
    auto r = app_.call([&] {
      pb::VehicleList l;
      l.set_gcs_sysid(app_.config().fleet.gcs_sysid);
      for (const auto& v : app_.fleet().all()) {
        const auto& c = v->config();
        auto* i = l.add_vehicles();
        i->set_callsign(c.callsign);
        i->set_sysid(c.id.sysid);
        i->set_role(std::string(to_string(c.role)));
        i->set_band_m(static_cast<float>(c.band_m));
        i->set_kit_slots(static_cast<uint32_t>(c.kits.size()));
      }
      return l;
    });
    if (!r) return {grpc::StatusCode::UNAVAILABLE, r.error().describe()};
    *out = std::move(*r);
    return Status::OK;
  }
  Status AddVehicle(ServerContext* ctx, const pb::AddVehicleRequest* r, pb::CommandAck* ack) override {
    auto vc = to_config(*r);
    if (!vc) return ack_status(rs::Status{fail(vc.error())}, ack);
    const auto a = actor(ctx, true);
    auto st = app_.call([&, cfg = std::move(*vc)]() mutable { return app_.add_vehicle(std::move(cfg), a.name); });
    return ack_status(flat(st), ack);
  }
  Status RemoveVehicle(ServerContext* ctx, const pb::RemoveVehicleRequest* r, pb::CommandAck* ack) override {
    const auto a = actor(ctx, true);
    auto st = app_.call([&] { return app_.remove_vehicle(r->vehicle().vehicle(), r->force(), a.name); });
    return ack_status(flat(st), ack);
  }
  Status GetDiagnostics(ServerContext*, const pb::DiagnosticsRequest* r, pb::Diagnostics* out) override {
    auto j = app_.call([&] { return app_.diagnostics(r->vehicle().vehicle()); });
    if (!j) {
      fill_error(out->mutable_error(), j.error());
    } else if (!*j) {
      fill_error(out->mutable_error(), j->error());
    } else {
      out->set_ok(true);
      out->set_json((*j)->dump(2));
    }
    return Status::OK;
  }
  Status ListDiscovered(ServerContext*, const pb::Empty*, pb::DiscoveredList* out) override {
    auto l = app_.call([&] { return app_.discovered(); });
    if (!l) return {grpc::StatusCode::UNAVAILABLE, l.error().describe()};
    for (const auto& d : *l) {
      auto* o = out->add_systems();
      o->set_sysid(d.sysid);
      o->set_compid(d.compid);
      o->set_heard_on(d.heard_on);
      o->set_endpoint(d.endpoint);
      o->set_mav_type(d.mav_type);
      o->set_autopilot(d.autopilot);
      o->set_messages(d.messages);
      o->set_last_seen_age_s(d.last_seen_age_s);
    }
    return Status::OK;
  }
  Status ExportFleet(ServerContext*, const pb::Empty*, pb::FleetYaml* out) override {
    auto y = app_.call([&] { return app_.fleet_yaml(); });
    if (!y) return {grpc::StatusCode::UNAVAILABLE, y.error().describe()};
    out->set_yaml(std::move(*y));
    return Status::OK;
  }
  Status GotoGroup(ServerContext* ctx, const pb::GotoGroupRequest* r, pb::CommandAck* ack) override {
    if (r->target().frame() == pb::ALT_AMSL) {
      ack->set_accepted(false);
      fill_error(ack->mutable_error(), make_error(ErrorCode::kNotImplemented, "AMSL targets: use ALT_REL_HOME"));
      return Status::OK;
    }
    const double spacing = r->spacing_m() > 0 ? r->spacing_m() : 5.0;
    const auto a = actor(ctx, r->confirmed());
    auto res = app_.call([&, a] {
      return app_.commander().goto_group(r->vehicles(), r->target().lat_deg(), r->target().lon_deg(), r->target().alt_m(),
                                         spacing, r->bypass_checks(), a);
    });
    return to_ack(res, ack, a.correlation_id);
  }
  Status GetGeofence(ServerContext*, const pb::Empty*, pb::Geofence* out) override {
    const auto f = app_.call([this] { return app_.config().policy.geofence; });
    if (!f) return {grpc::StatusCode::UNAVAILABLE, f.error().describe()};
    for (const auto& v : f->polygon.vertices) {
      auto* o = out->add_polygon();
      o->set_lat_deg(v.lat_deg);
      o->set_lon_deg(v.lon_deg);
    }
    out->set_max_alt_m(f->max_alt_m);
    return Status::OK;
  }
  Status SetGeofence(ServerContext* ctx, const pb::SetGeofenceRequest* r, pb::CommandAck* ack) override {
    GeofencePolicy f;
    f.max_alt_m = r->fence().max_alt_m();
    for (const auto& v : r->fence().polygon()) f.polygon.vertices.push_back({v.lat_deg(), v.lon_deg()});
    const auto a = actor(ctx, r->confirmed());
    return ack_status(flat(app_.call([this, f = std::move(f), save = r->save(), a] { return app_.set_geofence(f, save, a); })), ack);
  }
  Status UploadGeofence(ServerContext* ctx, const pb::UploadGeofenceRequest* r, pb::CommandAck* ack) override {
    const auto a = actor(ctx, r->confirmed());
    return to_ack(app_.call([this, v = r->vehicle().vehicle(), a] { return app_.commander().upload_geofence(v, a); }), ack,
                  a.correlation_id);
  }
  Status RunPreflight(ServerContext*, const pb::PreflightRequest* r, pb::PreflightReport* out) override {
    // Like GetParam: waits for the vehicle on this RPC thread only.
    using Checks = Result<std::vector<app::PreflightCheck>>;
    auto prom = std::make_shared<std::promise<Checks>>();
    auto fut = prom->get_future();
    const auto posted = app_.call([this, v = r->vehicle().vehicle(), prom] {
      app_.preflight(v, [prom](Checks c) { prom->set_value(std::move(c)); });
    });
    if (!posted) {
      fill_error(out->mutable_error(), posted.error());
      return Status::OK;
    }
    if (fut.wait_for(10s) != std::future_status::ready) {
      fill_error(out->mutable_error(), make_error(ErrorCode::kTimeout, "the pre-flight check timed out"));
      return Status::OK;
    }
    const auto checks = fut.get();
    if (!checks) {
      fill_error(out->mutable_error(), checks.error());
      return Status::OK;
    }
    out->set_ok(true);
    out->set_result(std::string(app::to_string(app::overall(*checks))));
    for (const auto& c : *checks) {
      auto* o = out->add_checks();
      o->set_id(c.id);
      o->set_label(c.label);
      o->set_result(std::string(app::to_string(c.result)));
      o->set_detail(c.detail);
    }
    return Status::OK;
  }
  Status ChangeSysid(ServerContext* ctx, const pb::ChangeSysidRequest* r, pb::CommandAck* ack) override {
    const auto a = actor(ctx, r->confirmed());
    return to_ack(app_.call([&] { return app_.change_sysid(r->vehicle().vehicle(), r->sysid(), r->save(), a); }), ack, a.correlation_id);
  }
  Status ChangeGcsSysid(ServerContext* ctx, const pb::ChangeGcsSysidRequest* r, pb::CommandAck* ack) override {
    const auto a = actor(ctx, r->confirmed());
    return to_ack(app_.call([&] { return app_.change_gcs_sysid(r->sysid(), a); }), ack, a.correlation_id);
  }
  Status GetSignal(ServerContext*, const pb::SignalRequest* r, pb::SignalData* out) override {
    const double width = r->band_width_m() > 0 ? r->band_width_m() : 25.0;
    if (!(width >= 1 && width <= 10000)) return {grpc::StatusCode::INVALID_ARGUMENT, "band_width_m must be 1..10000"};
    auto d = app_.call([&] {
      pb::SignalData s;
      const auto& all = app_.signal().samples();
      if (!all.empty()) s.set_first_seq(all.front().seq);
      for (const auto& x : all) {
        if (x.seq <= r->after_seq()) continue;
        auto* o = s.add_samples();
        o->set_seq(x.seq);
        o->set_ts_unix_ms(x.ts_unix_ms);
        o->set_vehicle(x.callsign);
        o->set_lat_deg(x.lat_deg);
        o->set_lon_deg(x.lon_deg);
        o->set_alt_rel_m(x.alt_rel_m);
        o->set_distance_m(static_cast<float>(x.distance_m));
        if (x.rssi_dbm) o->set_rssi_dbm(*x.rssi_dbm);
        o->set_loss_pct(static_cast<float>(x.loss_pct));
        o->set_rtt_ms(static_cast<float>(x.rtt_ms));
        o->set_link(x.link);
      }
      for (const auto& b : app::signal_by_distance(all, r->vehicle(), width)) {
        auto* o = s.add_bands();
        o->set_from_m(static_cast<float>(b.from_m));
        o->set_to_m(static_cast<float>(b.to_m));
        o->set_samples(static_cast<uint32_t>(b.samples));
        o->set_link_losses(static_cast<uint32_t>(b.link_losses));
        if (b.rssi_avg_dbm) o->set_rssi_avg_dbm(*b.rssi_avg_dbm);
        if (b.rssi_min_dbm) o->set_rssi_min_dbm(*b.rssi_min_dbm);
        o->set_loss_avg_pct(static_cast<float>(b.loss_avg_pct));
        o->set_rtt_avg_ms(static_cast<float>(b.rtt_avg_ms));
      }
      return s;
    });
    if (!d) return {grpc::StatusCode::UNAVAILABLE, d.error().describe()};
    *out = std::move(*d);
    return Status::OK;
  }
  Status ClearSignal(ServerContext*, const pb::Empty*, pb::CommandAck* ack) override {
    return ack_status(app_.call([&] { app_.signal().clear(); }), ack);
  }
  Status GetTelemetry(ServerContext*, const pb::TelemetryFilter* f, pb::TelemetryBatch* out) override {
    fill(*app_.snapshot(), *f, out);
    return Status::OK;
  }
  Status StreamTelemetry(ServerContext* ctx, const pb::TelemetryFilter* f, grpc::ServerWriter<pb::TelemetryBatch>* w) override {
    const double hz = f->rate_hz() <= 0 ? 4.0 : std::min(10.0, static_cast<double>(f->rate_hz()));
    const auto period = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::duration<double>(1.0 / hz));
    while (!ctx->IsCancelled() && app_.running()) {
      pb::TelemetryBatch b;
      fill(*app_.snapshot(), *f, &b);
      if (!w->Write(b)) break;  // client went away; never let a slow client affect the core
      std::this_thread::sleep_for(period);
    }
    return Status::OK;
  }

 private:
  static void fill(const app::FleetSnapshot& s, const pb::TelemetryFilter& f, pb::TelemetryBatch* out) {
    out->set_ts_unix_ms(s.ts_unix_ms);
    for (const auto& r : s.vehicles) {
      if (!r.telem || !wanted(f.vehicles(), r.callsign)) continue;
      fill_telemetry(r, out->add_vehicles());
    }
  }
  app::GcsApp& app_;
};

class MissionSvc final : public pb::MissionService::Service {
 public:
  explicit MissionSvc(app::GcsApp& a) : app_(a) {}
  Status Abort(ServerContext* c, const pb::AbortRequest* r, pb::CommandAck* ack) override {
    const auto a = actor(c, true);
    const bool land_all = r->kind() == pb::LAND_ALL;
    return to_ack(app_.call([&] { return app_.commander().abort(land_all, a); }), ack, a.correlation_id);
  }
  Status RecallAll(ServerContext* c, const pb::Empty*, pb::CommandAck* ack) override {
    const auto a = actor(c, true);
    return to_ack(app_.call([&] { return app_.commander().recall_all(a); }), ack, a.correlation_id);
  }
  Status GetState(ServerContext*, const pb::Empty*, pb::MissionState* out) override {
    out->set_state(std::string(app::to_string(app_.snapshot()->mission)));
    out->set_profile(app_.config().profile.name);
    out->set_uptime_s(std::chrono::duration<double>(std::chrono::steady_clock::now() - app_.started_at()).count());
    return Status::OK;
  }

 private:
  app::GcsApp& app_;
};

class EventSvc final : public pb::EventService::Service {
 public:
  explicit EventSvc(app::GcsApp& a) : app_(a) {}
  Status Subscribe(ServerContext* ctx, const pb::EventFilter* f, grpc::ServerWriter<pb::Event>* w) override {
    auto& bus = app_.events();
    auto pass = [&](const Event& e) {
      if (static_cast<int>(e.severity) < static_cast<int>(f->min_severity())) return false;
      if (!f->vehicle().empty() && e.vehicle != f->vehicle()) return false;
      if (f->types().empty()) return true;
      for (const auto& t : f->types()) {
        if (t == e.type) return true;
      }
      return false;
    };
    uint64_t last = bus.last_seq();
    if (f->replay_last() > 0) {
      for (const auto& e : bus.last(std::min<uint32_t>(f->replay_last(), 2000))) {
        if (!pass(e)) continue;
        pb::Event out;
        fill_event(e, &out);
        if (!w->Write(out)) return Status::OK;
      }
    }
    while (!ctx->IsCancelled() && !bus.closed()) {
      if (!bus.wait_after(last, 500ms)) continue;
      for (const auto& e : bus.since(last, 500)) {
        last = e.seq;
        if (!pass(e)) continue;
        pb::Event out;
        fill_event(e, &out);
        if (!w->Write(out)) return Status::OK;
      }
    }
    return Status::OK;
  }

 private:
  app::GcsApp& app_;
};

class DevSvc final : public pb::DevService::Service {
 public:
  explicit DevSvc(app::GcsApp& a) : app_(a) {}
  Status InjectFailsafe(ServerContext* c, const pb::FailsafeInjection* r, pb::CommandAck* ack) override {
    safety::InjectedFailsafe k;
    switch (r->kind()) {
      case pb::BATTERY_LOW: k = safety::InjectedFailsafe::kBatteryLow; break;
      case pb::BATTERY_CRITICAL: k = safety::InjectedFailsafe::kBatteryCritical; break;
      case pb::GEOFENCE_BREACH: k = safety::InjectedFailsafe::kGeofenceBreach; break;
      case pb::GPS_LOSS: k = safety::InjectedFailsafe::kGpsLoss; break;
      default: return ack_status(fail(ErrorCode::kInvalidArgument, "failsafe kind required"), ack);
    }
    const auto dur = std::chrono::duration_cast<Duration>(std::chrono::duration<double>(r->duration_s() > 0 ? r->duration_s() : 30.0));
    const auto who = meta(c, "x-rs-actor", "dev");
    auto res = app_.call([&] { return app_.failsafe().inject(r->vehicle().vehicle(), k, dur, who); });
    return ack_status(res ? *res : rs::Status(fail(res.error())), ack);
  }
  Status ClearFailsafes(ServerContext* c, const pb::VehicleRef* r, pb::CommandAck* ack) override {
    const auto who = meta(c, "x-rs-actor", "dev");
    auto res = app_.call([&] { return app_.failsafe().clear(r->vehicle(), who); });
    return ack_status(res ? *res : rs::Status(fail(res.error())), ack);
  }
  Status InjectFault(ServerContext* c, const pb::FaultSpec* r, pb::CommandAck* ack) override {
    if (r->duration_s() <= 0 || r->duration_s() > 600) {
      return ack_status(fail(ErrorCode::kInvalidArgument, "duration_s must be in (0, 600]"), ack);
    }
    if (r->loss_pct() < 0 || r->loss_pct() > 100) return ack_status(fail(ErrorCode::kInvalidArgument, "loss_pct 0-100"), ack);
    const auto who = meta(c, "x-rs-actor", "dev");
    auto res = app_.call([&] {
      comms::FaultConfig f;
      f.loss_pct = r->loss_pct();
      f.delay = std::chrono::milliseconds(r->delay_ms());
      f.jitter = std::chrono::milliseconds(r->jitter_ms());
      f.blackout = r->blackout();
      f.uplink = r->direction() != pb::DOWNLINK_ONLY;
      f.downlink = r->direction() != pb::UPLINK_ONLY;
      f.until = Clock::now() + std::chrono::duration_cast<Duration>(std::chrono::duration<double>(r->duration_s()));
      return app_.inject_fault(r->vehicle().vehicle().empty() ? "all" : r->vehicle().vehicle(), r->transport(), f, who);
    });
    return ack_status(res ? *res : rs::Status(fail(res.error())), ack);
  }
  Status ClearFaults(ServerContext* c, const pb::Empty*, pb::CommandAck* ack) override {
    const auto who = meta(c, "x-rs-actor", "dev");
    auto res = app_.call([&] { app_.clear_faults(who); });
    return ack_status(res ? rs::Status(ok()) : rs::Status(fail(res.error())), ack);
  }
  Status SendCommandLong(ServerContext* c, const pb::CommandLongRequest* r, pb::CommandAck* ack) override {
    if (r->params_size() > 7 || r->command() > 65535) return ack_status(fail(ErrorCode::kInvalidArgument, "max 7 params, command < 65536"), ack);
    std::array<float, 7> p{};
    for (int i = 0; i < r->params_size(); ++i) p[static_cast<size_t>(i)] = r->params(i);
    const auto a = actor(c, true);
    auto res = app_.call([&] { return app_.commander().command_long(r->vehicle().vehicle(), static_cast<uint16_t>(r->command()), p, a); });
    return to_ack(res, ack, a.correlation_id);
  }
  Status SetLogLevel(ServerContext*, const pb::LogLevelRequest* r, pb::Empty*) override {
    auto lvl = parse_level(r->level());
    if (!lvl) return {grpc::StatusCode::INVALID_ARGUMENT, "level must be trace/debug/info/warn/error/critical/off"};
    app_.levels().set(r->module(), *lvl);
    app_.logger()->info("log level changed", {{"target_module", r->module().empty() ? "<default>" : r->module()}, {"level", r->level()}});
    return Status::OK;
  }
  Status DumpState(ServerContext*, const pb::Empty*, pb::StateDump* out) override {
    auto j = app_.call([&] { return app_.dump(); });
    if (!j) return {grpc::StatusCode::UNAVAILABLE, j.error().describe()};
    out->set_json(j->dump(2));
    return Status::OK;
  }

 private:
  app::GcsApp& app_;
};

class TargetSvc final : public pb::TargetService::Service {
 public:
  explicit TargetSvc(app::GcsApp& a) : app_(a) {}

  Status GetBoard(ServerContext*, const pb::Empty*, pb::Board* out) override {
    auto b = app_.call([&] { return board(); });
    if (!b) return {grpc::StatusCode::UNAVAILABLE, b.error().describe()};
    *out = std::move(*b);
    return Status::OK;
  }
  Status UpsertTarget(ServerContext* ctx, const pb::UpsertTargetRequest* r, pb::CommandAck* ack) override {
    const auto& t = r->target();
    app::TargetRow row;
    row.id = t.id();
    row.lat = t.lat_deg();
    row.lon = t.lon_deg();
    row.sigma_m = t.sigma_m();
    row.status = t.status();
    row.n_obs = t.n_obs();
    row.confidence = t.confidence();
    row.note = t.note();
    row.task_id = t.task_id();
    const auto a = actor(ctx, true);
    auto st = app_.call([&, row]() mutable { return app_.desk().upsert_target(std::move(row), a.name); });
    return ack_status(flat(st), ack);
  }
  Status DispatchDelivery(ServerContext* ctx, const pb::DispatchRequest* r, pb::DispatchAck* out) override {
    auto* ack = out->mutable_ack();
    if (r->expiry_s() > 65535) return ack_status(rs::Status{fail(ErrorCode::kInvalidArgument, "expiry_s too large")}, ack);
    app::DispatchRequest d;
    d.vehicle = r->vehicle();
    d.target_id = r->target_id();
    d.lat = r->lat_deg();
    d.lon = r->lon_deg();
    if (r->drop_alt_m() > 0) d.drop_alt_m = r->drop_alt_m();
    if (r->expiry_s() > 0) d.expiry_s = static_cast<uint16_t>(r->expiry_s());
    const auto a = actor(ctx, true);
    d.actor = a.name;
    auto id = app_.call([&] { return app_.desk().dispatch(d); });
    if (!id) return ack_status(rs::Status{fail(id.error())}, ack);
    if (!*id) return ack_status(rs::Status{fail(id->error())}, ack);
    out->set_task_id(**id);
    ack->set_accepted(true);
    ack->set_correlation_id(fmt::format("task-{}", **id));
    return Status::OK;
  }
  Status AbortDelivery(ServerContext* ctx, const pb::AbortDeliveryRequest* r, pb::CommandAck* ack) override {
    const auto a = actor(ctx, true);
    auto st = app_.call([&] { return app_.desk().abort(r->task_id(), a.name); });
    return ack_status(flat(st), ack);
  }
  Status SetModule(ServerContext* ctx, const pb::SetModuleRequest* r, pb::CommandAck* ack) override {
    const auto a = actor(ctx, true);
    if (r->module() != "survey") {
      return ack_status(rs::Status{fail(make_error(ErrorCode::kInvalidArgument, "unknown module (only \"survey\")")
                                            .with("module", r->module()))}, ack);
    }
    auto st = app_.call([&] { return app_.desk().set_survey(r->vehicle(), r->enable(), a.name); });
    return ack_status(flat(st), ack);
  }
  Status SetAutoDispatch(ServerContext* ctx, const pb::AutoDispatchRequest* r, pb::CommandAck* ack) override {
    const auto a = actor(ctx, true);
    auto st = app_.call([&] { app_.desk().set_auto_dispatch(r->on(), a.name); });
    return ack_status(st, ack);
  }

 private:
  // Executor thread.
  pb::Board board() {
    const auto& desk = app_.desk();
    pb::Board b;
    b.set_auto_dispatch(desk.auto_dispatch());
    for (const auto& [id, t] : desk.targets()) {
      auto* o = b.add_targets();
      o->set_id(id);
      o->set_lat_deg(t.lat);
      o->set_lon_deg(t.lon);
      o->set_sigma_m(t.sigma_m);
      o->set_status(t.status);
      o->set_n_obs(t.n_obs);
      o->set_confidence(t.confidence);
      o->set_note(t.note);
      o->set_task_id(t.task_id);
      o->set_updated_unix_ms(t.updated_unix_ms);
    }
    for (const auto& [id, t] : desk.tasks()) {
      auto* o = b.add_tasks();
      o->set_task_id(id);
      o->set_target_id(t.target_id);
      o->set_vehicle(t.vehicle);
      o->set_sysid(t.sysid);
      o->set_lat_deg(t.lat);
      o->set_lon_deg(t.lon);
      o->set_drop_alt_m(t.drop_alt_m);
      o->set_cruise_alt_m(t.cruise_alt_m);
      o->set_expiry_s(t.expiry_s);
      o->set_phase(std::string(app::to_string(t.phase)));
      o->set_reason(t.reason);
      o->set_kits_mask(t.kits_mask);
      o->set_actor(t.actor);
      o->set_created_unix_ms(t.created_unix_ms);
      o->set_updated_unix_ms(t.updated_unix_ms);
      o->set_is_final(app::is_final(t.phase));
      for (const auto& [ph, ts] : t.history) {
        auto* h = o->add_history();
        h->set_phase(ph);
        h->set_ts_unix_ms(ts);
      }
    }
    for (const auto& r : desk.reports()) {
      auto* o = b.add_reports();
      o->set_scout(r.scout);
      o->set_sysid(r.sysid);
      o->set_track_id(r.track_id);
      o->set_report_seq(r.report_seq);
      o->set_lat_deg(r.lat);
      o->set_lon_deg(r.lon);
      o->set_sigma_m(r.sigma_m);
      o->set_confidence(r.confidence);
      o->set_n_obs(r.n_obs);
      o->set_multiplicity(r.multiplicity);
      o->set_observed_unix_ms(r.observed_unix_ms);
      o->set_received_unix_ms(r.received_unix_ms);
    }
    const auto now = std::chrono::steady_clock::now();  // same clock as the real scheduler
    for (const auto& v : app_.fleet().all()) {
      const auto m = desk.module(v->config().id.sysid);
      const auto want = desk.module_want(v->config().id.sysid);
      if (!m && !want) continue;  // a drone that was never heard but has a pending command still gets an entry
      auto* o = b.add_modules();
      o->set_vehicle(v->config().callsign);
      o->set_sysid(v->config().id.sysid);
      if (m) {
        o->set_role(m->role == 1 ? "survey" : m->role == 2 ? "delivery" : "unknown");
        o->set_health(m->health);
        o->set_state(m->state);
        o->set_uptime_s(m->uptime_s);
        o->set_version(m->version);
        o->set_age_s(std::chrono::duration<double>(now - m->last_rx).count());
      } else {
        o->set_role("unknown");
        o->set_age_s(-1);
      }
      if (want) {
        o->set_want(want->enable ? "on" : "off");
        o->set_want_confirmed(want->confirmed);
        o->set_want_attempts(static_cast<uint32_t>(want->send_attempts));
      }
    }
    return b;
  }
  app::GcsApp& app_;
};

class RouteSvc final : public pb::RouteService::Service {
 public:
  explicit RouteSvc(app::GcsApp& a) : app_(a) {}

  Status FollowRoute(ServerContext* ctx, const pb::FollowRouteRequest* r, pb::FollowRouteAck* out) override {
    auto* ack = out->mutable_ack();
    if (r->on_end() < pb::ROUTE_END_HOLD || r->on_end() > pb::ROUTE_END_LAND) {
      return ack_status(rs::Status{fail(ErrorCode::kInvalidArgument, "unknown on_end")}, ack);
    }
    app::RouteRequest q;
    q.vehicle = r->vehicle();
    q.waypoints.reserve(static_cast<size_t>(r->waypoints_size()));
    for (const auto& w : r->waypoints()) q.waypoints.push_back({w.lat_deg(), w.lon_deg(), w.alt_rel_m(), w.hold_s()});
    if (r->acceptance_m() != 0) q.acceptance_m = r->acceptance_m();
    if (r->leg_timeout_s() != 0) q.leg_timeout_s = r->leg_timeout_s();
    q.on_end = static_cast<app::RouteEnd>(r->on_end());
    q.source = r->source();
    const auto a = actor(ctx, r->confirmed());
    auto id = app_.call([&, a] { return app_.commander().follow_route(std::move(q), a); });
    if (!id) return ack_status(rs::Status{fail(id.error())}, ack);
    if (!*id) return ack_status(rs::Status{fail(id->error())}, ack);
    out->set_route_id(**id);
    ack->set_accepted(true);
    ack->set_correlation_id(fmt::format("route-{}", **id));
    return Status::OK;
  }
  Status PauseRoute(ServerContext* ctx, const pb::RouteRef* r, pb::CommandAck* ack) override {
    const auto a = actor(ctx, false);
    return ack_status(flat(app_.call([&] { return app_.commander().pause_route(r->route_id(), a); })), ack);
  }
  Status ResumeRoute(ServerContext* ctx, const pb::RouteRef* r, pb::CommandAck* ack) override {
    const auto a = actor(ctx, false);
    return ack_status(flat(app_.call([&] { return app_.commander().resume_route(r->route_id(), a); })), ack);
  }
  Status CancelRoute(ServerContext* ctx, const pb::RouteRef* r, pb::CommandAck* ack) override {
    const auto a = actor(ctx, false);
    return ack_status(flat(app_.call([&] { return app_.commander().cancel_route(r->route_id(), a); })), ack);
  }
  Status ListRoutes(ServerContext*, const pb::Empty*, pb::RouteList* out) override {
    auto res = app_.call([&] {
      pb::RouteList l;
      std::vector<const app::RouteRow*> rows;
      for (const auto& [id, r] : app_.routes().routes()) rows.push_back(&r);
      // Running and paused first, then newest first.
      std::ranges::stable_sort(rows, [](const auto* a, const auto* b) {
        const bool la = a->state == app::RouteState::kActive || a->state == app::RouteState::kPaused;
        const bool lb = b->state == app::RouteState::kActive || b->state == app::RouteState::kPaused;
        return la != lb ? la : a->id > b->id;
      });
      for (const auto* r : rows) {
        auto* o = l.add_routes();
        o->set_route_id(r->id);
        o->set_vehicle(r->vehicle);
        for (const auto& w : r->waypoints) {
          auto* ow = o->add_waypoints();
          ow->set_lat_deg(w.lat_deg);
          ow->set_lon_deg(w.lon_deg);
          ow->set_alt_rel_m(w.alt_rel_m);
          ow->set_hold_s(w.hold_s);
        }
        o->set_current(static_cast<uint32_t>(r->current));
        o->set_state(std::string(app::to_string(r->state)));
        o->set_reason(r->reason);
        o->set_on_end(static_cast<pb::RouteEnd>(r->on_end));
        o->set_acceptance_m(r->acceptance_m);
        o->set_source(r->source);
        o->set_actor(r->actor);
        o->set_created_unix_ms(r->created_unix_ms);
        o->set_updated_unix_ms(r->updated_unix_ms);
        o->set_distance_to_next_m(r->distance_to_next_m);
      }
      return l;
    });
    if (!res) return Status(grpc::StatusCode::UNAVAILABLE, res.error().message);
    *out = std::move(*res);
    return Status::OK;
  }

 private:
  app::GcsApp& app_;
};

// ------------------------------------------------------------------------------------------ console
// One text command per call (rs::app::console grammar). Commands run through FleetCommander, so policy, audit
// and route cancelling are the same as for the typed RPCs; the call then follows the command's events
// (correlation id) until its final result. `watch` subscribes to the vehicle's inbound MAVLink on the executor
// and writes from this RPC thread, so the executor never waits on the network.
class ConsoleSvc final : public pb::ConsoleService::Service {
 public:
  explicit ConsoleSvc(app::GcsApp& a) : app_(a) {}

  Status Run(ServerContext* c, const pb::ConsoleRequest* r, grpc::ServerWriter<pb::ConsoleOutput>* w) override {
    namespace con = app::console;
    Out out{w};
    auto cmd = con::parse(r->line());
    if (!cmd) return out.error(cmd.error());
    if (cmd->verb == con::Verb::kHelp) return out.done(con::help_text());
    auto sysid = app_.call([&]() -> std::optional<uint8_t> {
      auto* v = app_.fleet().find(r->vehicle());
      return v ? std::optional<uint8_t>(v->config().id.sysid) : std::nullopt;
    });
    if (!sysid) return out.error(sysid.error());
    if (!*sysid) return out.error(make_error(ErrorCode::kNotFound, "unknown vehicle").with("vehicle", r->vehicle()));
    const std::string v = r->vehicle();
    if (cmd->verb == con::Verb::kWatch) {
      auto watching = open_watch(**sysid, cmd->msgids, cmd->rate_hz);
      if (!watching) return out.error(watching.error());
      const auto n = cmd->msgids.size();
      out.info(fmt::format("watching {} (stop to end)", n == 0 ? "all messages" : fmt::format("{} message types", n)));
      return drain(c, out, *watching, cmd->duration_s, 0);
    }
    // `request`: listen before sending, because the autopilot may send the message before its COMMAND_ACK.
    std::optional<Watch> reply;
    if (cmd->verb == con::Verb::kRequest) {
      auto listening = open_watch(**sysid, cmd->msgids, 50);
      if (!listening) return out.error(listening.error());
      reply = std::move(*listening);
    }
    if (cmd->verb == con::Verb::kParamGet) return param_get(out, v, cmd->text);

    auto a = actor(c, r->confirmed());
    a.name = a.name + " (console)";
    if (a.correlation_id.empty()) a.correlation_id = fmt::format("console-{}", next_id_++);
    const uint64_t since = app_.events().last_seq();
    auto res = app_.call([&]() -> Result<app::Accepted> {
      auto& fc = app_.commander();
      switch (cmd->verb) {
        case con::Verb::kArm: return fc.arm(v, cmd->force, a);
        case con::Verb::kDisarm: return fc.disarm(v, cmd->force, a);
        case con::Verb::kMode: return fc.set_mode(v, cmd->text, a);
        case con::Verb::kTakeoff: return fc.takeoff(v, cmd->value, a);
        case con::Verb::kHold: return fc.hold(v, a);
        case con::Verb::kRtl: return fc.rtl(v, a);
        case con::Verb::kLand: return fc.land(v, a);
        case con::Verb::kServo: return fc.set_servo(v, cmd->channel, cmd->pwm, a);
        case con::Verb::kParamSet: return fc.set_param(v, cmd->text, cmd->value, a);
        default: return fc.command_long(v, cmd->mav_cmd, cmd->params, a);
      }
    });
    if (!res) return out.error(res.error());
    if (!*res) return out.error(res->error());
    out.info(fmt::format("sent ({})", a.correlation_id));
    // Ops built from several MAVLink commands end with one OperationResult; raw MAV_CMDs end with their CommandResult.
    const char* final_type = cmd->raw() ? "CommandResult" : "OperationResult";
    const bool ok = follow(c, out, a.correlation_id, since, final_type);
    if (reply) {
      if (!ok) return Status::OK;
      return drain(c, out, *reply, 3, 1);  // show the message that was asked for
    }
    return Status::OK;
  }

 private:
  struct Out {
    grpc::ServerWriter<pb::ConsoleOutput>* w;
    bool write(pb::ConsoleKind k, const std::string& text) {
      pb::ConsoleOutput o;
      o.set_kind(k);
      o.set_text(text);
      o.set_ts_unix_ms(std::chrono::duration_cast<std::chrono::milliseconds>(
                           std::chrono::system_clock::now().time_since_epoch()).count());
      return w->Write(o);
    }
    bool info(const std::string& t) { return write(pb::CONSOLE_INFO, t); }
    Status done(const std::string& t) {
      write(pb::CONSOLE_RESULT, t);
      return Status::OK;
    }
    Status error(const Error& e) {
      pb::ConsoleOutput o;
      o.set_kind(pb::CONSOLE_ERROR);
      o.set_text(e.describe());
      fill_error(o.mutable_error(), e);
      w->Write(o);
      return Status::OK;
    }
  };

  static constexpr auto kFollowFor = 60s;  // takeoff and mode changes report within seconds; this is a backstop

  // Prints this command's events until `final_type` arrives. Returns whether it succeeded.
  bool follow(ServerContext* c, Out& out, const std::string& corr, uint64_t last, const char* final_type) {
    auto& bus = app_.events();
    const auto deadline = std::chrono::steady_clock::now() + kFollowFor;
    while (!c->IsCancelled() && !bus.closed() && std::chrono::steady_clock::now() < deadline) {
      if (!bus.wait_after(last, 500ms)) continue;
      for (const auto& e : bus.since(last, 500)) {
        last = e.seq;
        if (e.correlation_id != corr) continue;
        const bool good = e.details.value("ok", true);
        if (e.type == final_type) {
          if (good) {
            out.done(e.type == "CommandResult" ? command_line(e) : e.message);
          } else {
            out.error(make_error(ErrorCode::kFailed, e.type == "CommandResult" ? command_line(e) : e.message));
          }
          return good;
        }
        if (e.type == "CommandResult") {
          out.info(command_line(e));
        } else {
          out.info(e.message);
        }
      }
    }
    if (!c->IsCancelled()) {
      out.error(make_error(ErrorCode::kTimeout, "no final result yet; the command may still complete (see Events)")
                    .with("correlation_id", corr));
    }
    return false;
  }

  static std::string command_line(const Event& e) {
    std::string s = fmt::format("{} {}", e.details.value("command", std::string{"command"}),
                                e.details.value("mav_result", std::string{e.details.value("ok", false) ? "OK" : "NO ACK"}));
    if (e.details.contains("error")) s += fmt::format(": {}", e.details.value("error", std::string{}));
    return s + fmt::format(" ({} tries, {} ms)", e.details.value("attempts", 0), e.details.value("elapsed_ms", 0));
  }

  Status param_get(Out& out, const std::string& v, const std::string& name) {
    auto prom = std::make_shared<std::promise<Result<float>>>();
    auto fut = prom->get_future();
    auto posted = app_.call([&, prom] {
      app_.commander().get_param(v, name, [prom](Result<float> x) { prom->set_value(std::move(x)); });
    });
    if (!posted) return out.error(posted.error());
    if (fut.wait_for(8s) != std::future_status::ready) {
      return out.error(make_error(ErrorCode::kTimeout, "parameter read timed out").with("param", name));
    }
    auto x = fut.get();
    if (!x) return out.error(x.error());
    return out.done(fmt::format("{} = {:.7g}", name, *x));
  }

  struct WatchQueue {
    std::mutex m;
    std::condition_variable cv;
    std::deque<std::string> lines;
    size_t dropped{0};
    std::map<uint32_t, std::chrono::steady_clock::time_point> next_ok;  // executor thread only
  };
  static constexpr size_t kWatchBacklog = 500;

  // Unsubscribes on the executor when the last copy goes away, on every return path of Run.
  struct Watch {
    std::shared_ptr<WatchQueue> q;
    std::shared_ptr<void> closer;
  };

  // Subscribes (on the executor) to one vehicle's messages; lines queue up until drain() writes them.
  Result<Watch> open_watch(uint8_t sysid, const std::vector<uint32_t>& ids, float rate_hz) {
    auto q = std::make_shared<WatchQueue>();
    auto sub = std::make_shared<comms::Subscription>();
    const auto gap = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(1.0 / std::max(rate_hz, 0.1F)));
    comms::MessageFilter filter{sysid, ids};
    auto started = app_.call([&, q, sub] {
      *sub = app_.pipeline().subscribe(filter, [q, gap](const comms::InboundMessage& in) {
        const auto now = std::chrono::steady_clock::now();
        auto& next = q->next_ok[in.msg.msgid];
        if (now < next) return;  // rate limit per message type, before the formatting cost
        next = now + gap;
        std::string line = mav::to_text(in.msg);
        {
          std::lock_guard lk(q->m);
          if (q->lines.size() >= kWatchBacklog) {
            q->lines.pop_front();
            ++q->dropped;
          }
          q->lines.push_back(std::move(line));
        }
        q->cv.notify_one();
      });
    });
    if (!started) return fail(started.error());
    std::shared_ptr<void> closer(nullptr, [&app = app_, sub](void*) { app.post([sub] { *sub = comms::Subscription{}; }); });
    return Watch{q, closer};
  }

  // Writes queued lines until cancelled, `duration_s` (0 = no limit) or `max_lines` (0 = no limit).
  Status drain(ServerContext* c, Out& out, const Watch& w, float duration_s, size_t max_lines) {
    auto& q = w.q;
    const auto end = duration_s > 0 ? std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                                                         std::chrono::duration<double>(duration_s))
                                    : std::chrono::steady_clock::time_point::max();
    size_t written = 0, dropped_reported = 0;
    bool open = true;
    while (open && !c->IsCancelled() && std::chrono::steady_clock::now() < end && (max_lines == 0 || written < max_lines)) {
      std::deque<std::string> batch;
      size_t dropped = 0;
      {
        std::unique_lock lk(q->m);
        q->cv.wait_for(lk, 200ms, [&] { return !q->lines.empty(); });
        batch.swap(q->lines);
        dropped = q->dropped;
      }
      if (dropped > dropped_reported) {
        open = out.info(fmt::format("{} lines dropped: the client reads slower than messages arrive", dropped - dropped_reported));
        dropped_reported = dropped;
      }
      for (auto& line : batch) {
        if (!open || (max_lines && written >= max_lines)) break;
        open = out.write(pb::CONSOLE_MESSAGE, line);
        ++written;
      }
    }
    if (max_lines && written == 0 && !c->IsCancelled()) {
      return out.error(make_error(ErrorCode::kTimeout, "the vehicle acknowledged but did not send the message"));
    }
    return out.done(fmt::format("{} messages shown", written));
  }

  app::GcsApp& app_;
  std::atomic<uint64_t> next_id_{1};
};

struct GrpcServer::Services {
  explicit Services(app::GcsApp& a)
      : vehicle(a), fleet(a), mission(a), events(a), dev(a), targets(a), routes(a), console(a) {}
  VehicleSvc vehicle;
  FleetSvc fleet;
  MissionSvc mission;
  EventSvc events;
  DevSvc dev;
  TargetSvc targets;
  RouteSvc routes;
  ConsoleSvc console;
};

GrpcServer::GrpcServer(app::GcsApp& app) : app_(app), services_(std::make_unique<Services>(app)) {}

GrpcServer::~GrpcServer() { shutdown(); }

Result<int> GrpcServer::start(const std::string& listen) {
  const auto& prof = app_.config().profile;
  if (prof.grpc_reflection) grpc::reflection::InitProtoReflectionServerBuilderPlugin();
  grpc::ServerBuilder b;
  int port = 0;
  b.AddListeningPort(listen, grpc::InsecureServerCredentials(), &port);
  b.RegisterService(&services_->vehicle);
  b.RegisterService(&services_->fleet);
  b.RegisterService(&services_->mission);
  b.RegisterService(&services_->events);
  b.RegisterService(&services_->targets);
  b.RegisterService(&services_->routes);
  b.RegisterService(&services_->console);
  if (prof.dev_service) b.RegisterService(&services_->dev);
  server_ = b.BuildAndStart();
  if (!server_ || port == 0) {
    return fail(make_error(ErrorCode::kServiceUnavailable, "gRPC server failed to start").with("listen", listen));
  }
  app_.logger()->info("gRPC listening", {{"listen", listen}, {"port", std::to_string(port)},
                                         {"dev_service", prof.dev_service ? "on" : "off"},
                                         {"reflection", prof.grpc_reflection ? "on" : "off"}});
  return port;
}

void GrpcServer::shutdown() {
  if (server_) {
    server_->Shutdown(std::chrono::system_clock::now() + 1s);
    server_.reset();
  }
}

}  // namespace rs::api
