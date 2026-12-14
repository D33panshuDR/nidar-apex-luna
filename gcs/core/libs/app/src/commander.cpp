#include "rs/app/commander.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <numbers>

#include <fmt/format.h>

#include "rs/app/param_file.hpp"

namespace rs::app {

std::string_view to_string(MissionState s) {
  switch (s) {
    case MissionState::kIdle: return "IDLE";
    case MissionState::kAbortedHold: return "ABORTED_HOLD";
    case MissionState::kRecalling: return "RECALLING";
    case MissionState::kLandingAll: return "LANDING_ALL";
  }
  return "?";
}

FleetCommander::FleetCommander(fleet::FleetRegistry& fleet, const Config& cfg, IScheduler& sched,
                               safety::FailsafeSupervisor* fs, persistence::EventStore* store,
                               std::shared_ptr<ILogger> log, IEventSink& events)
    : fleet_(fleet), cfg_(cfg), sched_(sched), fs_(fs), store_(store), log_(log->child({{"module", "commander"}})),
      events_(events) {}

Status FleetCommander::check_policy(Kind kind, const Actor& a) const {
  if (kind == Kind::kSafety) return ok();
  if (cfg_.profile.interventions_need_confirm && !a.confirmed) {
    return fail(make_error(ErrorCode::kRejectedByPolicy, "this intervention needs confirmation in this profile")
                    .with("profile", cfg_.profile.name));
  }
  return ok();
}

void FleetCommander::audit(std::string_view action, std::string_view target, const Actor& a,
                           const nlohmann::json& params, const Status& result) {
  const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
  if (store_) {
    store_->audit({ms, a.name, std::string(action), std::string(target), params.dump(), a.correlation_id,
                   result.has_value(), result ? "" : result.error().describe()});
  }
  log_->info("intervention", {{"action", std::string(action)}, {"target", std::string(target)}, {"actor", a.name},
                              {"correlation_id", a.correlation_id}, {"accepted", result ? "true" : "false"},
                              {"error", result ? "" : result.error().describe()}});
}

vehicle::Done FleetCommander::reporter(std::string op, std::string vehicle, std::string corr) {
  // Multi-step operations (takeoff, mode changes) report their final status as one event.
  return [this, op = std::move(op), vehicle = std::move(vehicle), corr = std::move(corr)](Status st) {
    auto e = make_event("OperationResult", st ? Severity::kInfo : Severity::kWarn,
                        st ? fmt::format("{} {} done", vehicle, op)
                           : fmt::format("{} {} failed: {}", vehicle, op, st.error().message));
    e.vehicle = vehicle;
    e.correlation_id = corr;
    e.details = {{"op", op}, {"ok", st.has_value()}};
    if (!st) {
      e.details["error_code"] = to_string(st.error().code);
      e.details["error"] = st.error().describe();
    }
    events_.publish(std::move(e));
  };
}

Result<Accepted> FleetCommander::dispatch(std::string_view action, std::string_view target, Kind kind, const Actor& a0,
                                          const nlohmann::json& params, const PerVehicle& fn) {
  Actor a = a0;
  if (a.correlation_id.empty()) a.correlation_id = new_id("corr");
  if (auto st = check_policy(kind, a); !st) {
    audit(action, target, a, params, st);
    return fail(std::move(st.error()));
  }
  auto vs = fleet_.resolve(target);
  if (!vs) {
    audit(action, target, a, params, fail(vs.error()));
    return fail(vs.error());
  }
  Accepted acc{"", a.correlation_id, {}};
  const vehicle::CommandContext ctx{a.name, a.correlation_id,
                                    kind == Kind::kSafety ? vehicle::Priority::kSafety : vehicle::Priority::kMission};
  static constexpr std::string_view kMoves[] = {"goto", "hold", "rtl", "land", "takeoff", "set_mode", "disarm"};
  const bool moves = std::find(std::begin(kMoves), std::end(kMoves), action) != std::end(kMoves);
  for (auto* v : *vs) {
    if (moves && routes_) routes_->cancel_for(v->config().id, fmt::format("operator {} by {}", action, a.name));
    acc.sub_command_ids.push_back(fn(*v, ctx).value);
  }
  acc.command_id = acc.sub_command_ids.size() == 1 ? acc.sub_command_ids[0] : a.correlation_id;
  audit(action, target, a, params, ok());
  return acc;
}

Result<Accepted> FleetCommander::arm(std::string_view v, bool force, const Actor& a) {
  return dispatch("arm", v, Kind::kIntervention, a, {{"force", force}}, [&](vehicle::IVehicle& x, const auto& ctx) {
    return x.arm(force, ctx, reporter("arm", x.config().callsign, ctx.correlation_id));
  });
}

Result<Accepted> FleetCommander::disarm(std::string_view v, bool force, const Actor& a) {
  return dispatch("disarm", v, Kind::kIntervention, a, {{"force", force}}, [&](vehicle::IVehicle& x, const auto& ctx) {
    return x.disarm(force, ctx, reporter("disarm", x.config().callsign, ctx.correlation_id));
  });
}

Result<Accepted> FleetCommander::set_mode(std::string_view v, std::string mode, const Actor& a) {
  return dispatch("set_mode", v, Kind::kIntervention, a, {{"mode", mode}}, [&](vehicle::IVehicle& x, const auto& ctx) {
    return x.set_mode(mode, ctx, reporter("set_mode " + mode, x.config().callsign, ctx.correlation_id));
  });
}

Result<Accepted> FleetCommander::takeoff(std::string_view v, float alt_m, const Actor& a) {
  if (alt_m > cfg_.policy.geofence.max_alt_m) {
    return fail(make_error(ErrorCode::kOutsideFence, "takeoff altitude above the ceiling").with("alt_m", fmt::format("{}", alt_m)));
  }
  if (auto vs = fleet_.resolve(v)) {
    for (const auto* x : *vs) {
      // A vehicle that is not connected fails later with a clearer error than "position unknown".
      if (!x->telemetry()->connected) continue;
      if (auto st = fleet::check_start_position(*x->telemetry(), cfg_.policy.geofence, cfg_.policy.failsafe.fence_margin_m); !st) {
        auto err = std::move(st.error()).with("vehicle", x->config().callsign);
        audit("takeoff", v, a, {{"alt_m", alt_m}}, fail(err));
        return fail(std::move(err));
      }
    }
  }
  return dispatch("takeoff", v, Kind::kIntervention, a, {{"alt_m", alt_m}}, [&](vehicle::IVehicle& x, const auto& ctx) {
    mission_ = MissionState::kIdle;
    return x.takeoff(alt_m, ctx, reporter("takeoff", x.config().callsign, ctx.correlation_id));
  });
}

Result<Accepted> FleetCommander::goto_position(std::string_view v, double lat, double lon, float alt_m, bool bypass,
                                               const Actor& a) {
  if (bypass && !cfg_.profile.dev_service) {
    return fail(make_error(ErrorCode::kDenied, "bypassing guards needs a dev profile").with("profile", cfg_.profile.name));
  }
  auto vs = fleet_.resolve(v);
  if (!vs) return fail(vs.error());
  if (vs->size() != 1) return fail(ErrorCode::kInvalidArgument, "goto targets exactly one vehicle");
  if (!bypass) {
    if (auto st = fleet::check_geofence({lat, lon}, alt_m, cfg_.policy.geofence, cfg_.policy.failsafe.fence_margin_m); !st) {
      audit("goto", v, a, {{"lat", lat}, {"lon", lon}, {"alt_m", alt_m}}, st);
      return fail(std::move(st.error()));
    }
    const auto all = views();
    fleet::VehicleView me;
    for (const auto& w : all) if (w.config->id == (*vs)[0]->config().id) me = w;
    if (auto st = fleet::check_deconfliction(me, {lat, lon}, alt_m, all, cfg_.policy.deconfliction); !st) {
      audit("goto", v, a, {{"lat", lat}, {"lon", lon}, {"alt_m", alt_m}}, st);
      return fail(std::move(st.error()));
    }
  }
  return dispatch("goto", v, Kind::kIntervention, a, {{"lat", lat}, {"lon", lon}, {"alt_m", alt_m}, {"bypass", bypass}},
                  [&](vehicle::IVehicle& x, const auto& ctx) {
                    return x.goto_position({lat, lon, alt_m}, ctx, reporter("goto", x.config().callsign, ctx.correlation_id));
                  });
}

Result<Accepted> FleetCommander::goto_group(std::string_view v, double lat, double lon, float alt_m, double spacing_m,
                                            bool bypass, const Actor& a0) {
  if (bypass && !cfg_.profile.dev_service) {
    return fail(make_error(ErrorCode::kDenied, "bypassing guards needs a dev profile").with("profile", cfg_.profile.name));
  }
  if (!(spacing_m >= 1.0 && spacing_m <= 200.0)) {
    return fail(make_error(ErrorCode::kInvalidArgument, "spacing must be 1..200 m").with("spacing_m", fmt::format("{}", spacing_m)));
  }
  auto vs = fleet_.resolve(v);
  if (!vs) return fail(vs.error());
  if (vs->empty()) return fail(make_error(ErrorCode::kNotFound, "no vehicles match").with("vehicles", std::string(v)));
  Actor a = a0;
  if (a.correlation_id.empty()) a.correlation_id = new_id("corr");
  const double n = static_cast<double>(vs->size());
  const double radius = vs->size() == 1 ? 0.0 : std::max(spacing_m, spacing_m * n / (2.0 * std::numbers::pi));
  struct Slot {
    vehicle::IVehicle* v;
    geo::LatLon p;
    float alt;
  };
  std::vector<Slot> slots;
  for (size_t i = 0; i < vs->size(); ++i) {
    const double ang = 2.0 * std::numbers::pi * static_cast<double>(i) / n;
    auto* x = (*vs)[i];
    const float alt = alt_m > 0 ? alt_m : static_cast<float>(x->config().band_m);
    slots.push_back({x, geo::offset({lat, lon}, radius * std::sin(ang), radius * std::cos(ang)), alt});
  }
  const nlohmann::json params{{"lat", lat}, {"lon", lon}, {"alt_m", alt_m}, {"spacing_m", spacing_m}, {"bypass", bypass}};
  if (!bypass) {
    const auto all = views();
    for (const auto& s : slots) {
      Status st = fleet::check_geofence(s.p, s.alt, cfg_.policy.geofence, cfg_.policy.failsafe.fence_margin_m);
      if (st) {
        fleet::VehicleView me;
        for (const auto& w : all) if (w.config->id == s.v->config().id) me = w;
        st = fleet::check_deconfliction(me, s.p, s.alt, all, cfg_.policy.deconfliction);
      }
      if (!st) {
        auto err = std::move(st.error()).with("vehicle", s.v->config().callsign);
        audit("goto_group", v, a, params, fail(err));
        return fail(std::move(err));
      }
    }
  }
  if (auto st = check_policy(Kind::kIntervention, a); !st) {
    audit("goto_group", v, a, params, st);
    return fail(std::move(st.error()));
  }
  Accepted acc{a.correlation_id, a.correlation_id, {}};
  const vehicle::CommandContext ctx{a.name, a.correlation_id, vehicle::Priority::kMission};
  for (const auto& s : slots) {
    if (routes_) routes_->cancel_for(s.v->config().id, fmt::format("operator goto_group by {}", a.name));
    acc.sub_command_ids.push_back(
        s.v->goto_position({s.p.lat_deg, s.p.lon_deg, s.alt}, ctx, reporter("goto", s.v->config().callsign, ctx.correlation_id)).value);
  }
  audit("goto_group", v, a, params, ok());
  return acc;
}

Result<Accepted> FleetCommander::hold(std::string_view v, const Actor& a) {
  return dispatch("hold", v, Kind::kSafety, a, {}, [&](vehicle::IVehicle& x, const auto& ctx) {
    return x.hold(ctx, reporter("hold", x.config().callsign, ctx.correlation_id));
  });
}

Result<Accepted> FleetCommander::rtl(std::string_view v, const Actor& a) {
  return dispatch("rtl", v, Kind::kSafety, a, {}, [&](vehicle::IVehicle& x, const auto& ctx) {
    return x.return_to_launch(ctx, reporter("rtl", x.config().callsign, ctx.correlation_id));
  });
}

Result<Accepted> FleetCommander::land(std::string_view v, const Actor& a) {
  return dispatch("land", v, Kind::kSafety, a, {}, [&](vehicle::IVehicle& x, const auto& ctx) {
    return x.land(ctx, reporter("land", x.config().callsign, ctx.correlation_id));
  });
}

Status FleetCommander::set_geofence(const GeofencePolicy& next, const Actor& a, const std::function<Status()>& apply) {
  Status st = check_policy(Kind::kIntervention, a);
  if (st) st = validate_geofence(next);
  for (const auto& v : fleet_.all()) {
    if (!st) break;
    const auto t = v->telemetry();
    if (!t->armed || t->alt_rel_m <= cfg_.policy.deconfliction.airborne_alt_m) continue;
    if (!t->has_position || !geo::contains(next.polygon, {t->lat_deg, t->lon_deg}) || t->alt_rel_m > next.max_alt_m) {
      st = fail(make_error(ErrorCode::kConflict, "an airborne drone would be outside the new geofence; land it first")
                    .with("vehicle", v->config().callsign));
    }
  }
  if (st) st = apply();
  nlohmann::json corners = nlohmann::json::array();
  for (const auto& p : next.polygon.vertices) corners.push_back({{"lat", p.lat_deg}, {"lon", p.lon_deg}});
  const nlohmann::json params{{"max_alt_m", next.max_alt_m}, {"polygon", corners}};
  audit("set_geofence", "", a, params, st);
  if (st) {
    auto e = make_event("GeofenceChanged", Severity::kWarn,
                        fmt::format("geofence changed: {} corners, ceiling {:.0f} m", next.polygon.vertices.size(), next.max_alt_m));
    e.actor = a.name;
    e.correlation_id = a.correlation_id;
    e.details = params;
    events_.publish(std::move(e));
  }
  return st;
}

Result<Accepted> FleetCommander::upload_geofence(std::string_view v, const Actor& a) {
  auto* x = fleet_.find(v);
  if (x && x->telemetry()->armed) {
    auto err = make_error(ErrorCode::kConflict, "the drone is armed; upload the geofence on the ground").with("vehicle", x->config().callsign);
    audit("upload_geofence", v, a, {}, fail(err));
    return fail(std::move(err));
  }
  return dispatch("upload_geofence", v, Kind::kIntervention, a, {{"corners", cfg_.policy.geofence.polygon.vertices.size()}},
                  [&](vehicle::IVehicle& y, const auto& ctx) {
                    const CommandId id{new_id("f")};
                    y.upload_fence(cfg_.policy.geofence.polygon, reporter("upload_geofence", y.config().callsign, ctx.correlation_id));
                    return id;
                  });
}

Result<Accepted> FleetCommander::set_home(std::string_view v, double lat, double lon, const Actor& a) {
  auto vs = fleet_.resolve(v);
  if (!vs) return fail(vs.error());
  if (vs->size() != 1) return fail(ErrorCode::kInvalidArgument, "set home of one vehicle at a time");
  const nlohmann::json params{{"lat", lat}, {"lon", lon}};
  if (auto st = fleet::check_geofence({lat, lon}, 0, cfg_.policy.geofence, cfg_.policy.failsafe.fence_margin_m); !st) {
    audit("set_home", v, a, params, st);
    return fail(std::move(st.error()));
  }
  return dispatch("set_home", v, Kind::kIntervention, a, params, [&](vehicle::IVehicle& x, const auto& ctx) {
    return x.set_home(lat, lon, ctx, reporter("set_home", x.config().callsign, ctx.correlation_id));
  });
}

Result<Accepted> FleetCommander::set_servo(std::string_view v, uint8_t ch, uint16_t pwm, const Actor& a) {
  return dispatch("set_servo", v, Kind::kIntervention, a, {{"channel", ch}, {"pwm", pwm}},
                  [&](vehicle::IVehicle& x, const auto& ctx) {
                    return x.set_servo(ch, pwm, ctx, reporter("set_servo", x.config().callsign, ctx.correlation_id));
                  });
}

Result<Accepted> FleetCommander::set_param(std::string_view v, std::string name, float value, const Actor& a) {
  return dispatch("set_param", v, Kind::kIntervention, a, {{"name", name}, {"value", value}},
                  [&](vehicle::IVehicle& x, const auto& ctx) {
                    const CommandId id{new_id("p")};
                    auto done = reporter("set_param " + name, x.config().callsign, ctx.correlation_id);
                    x.set_param(name, value, ctx.actor, [done](Result<float> r) {
                      done(r ? ok() : Status(fail(r.error())));
                    });
                    return id;
                  });
}

void FleetCommander::get_param(std::string_view v, std::string name, vehicle::ParamCallback cb) {
  auto* x = fleet_.find(v);
  if (!x) {
    cb(fail(make_error(ErrorCode::kNotFound, "unknown vehicle").with("vehicle", std::string(v))));
    return;
  }
  x->get_param(std::move(name), std::move(cb));
}

Result<Accepted> FleetCommander::ground_operation(
    std::string_view action, std::string_view v, const Actor& a0, const nlohmann::json& params,
    const std::function<Status(vehicle::IVehicle*, const Actor&, vehicle::Done)>& begin) {
  Actor a = a0;
  if (a.correlation_id.empty()) a.correlation_id = new_id("corr");
  auto* x = v.empty() ? nullptr : fleet_.find(v);
  Status st = check_policy(Kind::kIntervention, a);
  if (st && !v.empty() && !x) st = fail(make_error(ErrorCode::kNotFound, "unknown vehicle").with("vehicle", std::string(v)));
  if (st && x && x->telemetry()->armed) {
    st = fail(make_error(ErrorCode::kConflict, "the drone is armed; this is only allowed on the ground").with("vehicle", x->config().callsign));
  }
  const std::string callsign = x ? x->config().callsign : "";
  if (st) st = begin(x, a, reporter(std::string(action), callsign, a.correlation_id));
  audit(action, v, a, params, st);
  if (!st) return fail(std::move(st.error()));
  return Accepted{a.correlation_id, a.correlation_id, {}};
}

Result<Accepted> FleetCommander::fetch_params(std::string_view v, const Actor& a0) {
  Actor a = a0;
  a.confirmed = true;  // a read
  return ground_operation("fetch_params", v, a, {}, [](vehicle::IVehicle* x, const Actor&, vehicle::Done done) {
    if (!x) return Status(fail(ErrorCode::kInvalidArgument, "name one vehicle"));
    x->fetch_params(std::move(done));
    return ok();
  });
}

Result<Accepted> FleetCommander::reboot(std::string_view v, const Actor& a) {
  return ground_operation("reboot", v, a, {}, [](vehicle::IVehicle* x, const Actor& who, vehicle::Done done) {
    if (!x) return Status(fail(ErrorCode::kInvalidArgument, "name one vehicle"));
    x->command_long({MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, {1}, 1, {who.name, who.correlation_id, vehicle::Priority::kMission}},
                    [done](const vehicle::CommandOutcome& o) { done(o.status); });
    return ok();
  });
}

struct FleetCommander::ParamBatch {
  VehicleId id;
  std::string callsign;
  std::vector<std::pair<std::string, float>> values;
  Actor actor;
  size_t at{0};
  size_t applied{0};
  int unreachable{0};  // failures to reach the vehicle in a row
  nlohmann::json failed = nlohmann::json::array();
};

Result<Accepted> FleetCommander::set_params(std::string_view v, std::vector<std::pair<std::string, float>> values, const Actor& a) {
  nlohmann::json params = nlohmann::json::object();
  for (const auto& [name, value] : values) params[name] = value;
  return ground_operation("set_params", v, a, params, [&](vehicle::IVehicle* x, const Actor& who, const vehicle::Done&) {
    const auto bad = [](std::string why) { return Status(fail(ErrorCode::kInvalidArgument, std::move(why))); };
    if (!x) return bad("name one vehicle");
    if (values.empty()) return bad("no parameters given");
    for (const auto& [name, value] : values) {
      if (name.empty() || name.size() > 16) return bad("parameter names are 1-16 characters");
      if (!std::isfinite(value)) return bad(name + " needs a finite value");
      if (is_sysid_param(name)) return bad(name + " is the drone's own ID; use the sysid change, which keeps the fleet in step");
    }
    if (!batches_.insert(x->config().id).second) return Status(fail(ErrorCode::kConflict, "parameters are already being written to this drone"));
    auto b = std::make_shared<ParamBatch>();
    b->id = x->config().id;
    b->callsign = x->config().callsign;
    b->values = std::move(values);
    b->actor = who;
    next_param(b);
    return ok();
  });
}

void FleetCommander::next_param(const std::shared_ptr<ParamBatch>& b) {
  auto* v = fleet_.find(b->id);
  std::string stop;
  if (!v) stop = "the drone was removed";
  else if (v->telemetry()->armed) stop = "the drone was armed";
  else if (b->unreachable >= 3) stop = "not sent: the drone does not answer";
  if (stop.empty() && b->at < b->values.size()) {
    const auto [name, value] = b->values[b->at++];
    v->set_param(name, value, b->actor.name, [this, b, name](Result<float> r) {
      if (r) {
        ++b->applied;
        b->unreachable = 0;
      } else {
        b->unreachable = r.error().code == ErrorCode::kDenied ? 0 : b->unreachable + 1;
        b->failed.push_back({{"name", name}, {"error", r.error().message}});
      }
      next_param(b);
    });
    return;
  }
  for (; b->at < b->values.size(); ++b->at) b->failed.push_back({{"name", b->values[b->at].first}, {"error", stop}});
  batches_.erase(b->id);
  auto e = make_event("ParamsApplied", b->failed.empty() ? Severity::kInfo : Severity::kWarn,
                      b->failed.empty() ? fmt::format("{}: {} parameters written", b->callsign, b->applied)
                                        : fmt::format("{}: {} parameters written, {} not", b->callsign, b->applied, b->failed.size()));
  e.vehicle = b->callsign;
  e.actor = b->actor.name;
  e.correlation_id = b->actor.correlation_id;
  e.details = {{"applied", b->applied}, {"failed", b->failed}};
  events_.publish(std::move(e));
}

Result<Accepted> FleetCommander::command_long(std::string_view v, uint16_t cmd, std::array<float, 7> params, const Actor& a) {
  if (!cfg_.profile.dev_service) return fail(ErrorCode::kDenied, "raw commands need a dev profile");
  return dispatch("command_long", v, Kind::kIntervention, a, {{"command", cmd}, {"params", params}},
                  [&](vehicle::IVehicle& x, const auto& ctx) {
                    vehicle::CommandRequest r{cmd, params, 1, ctx};
                    r.ctx.priority = vehicle::Priority::kDev;
                    return x.command_long(std::move(r), nullptr);
                  });
}

Result<Accepted> FleetCommander::abort(bool land_all, const Actor& a) {
  auto r = land_all ? land("all", a) : hold("all", a);
  if (r) {
    mission_ = land_all ? MissionState::kLandingAll : MissionState::kAbortedHold;
    auto e = make_event("MissionAborted", Severity::kCritical, land_all ? "ABORT: land all" : "ABORT: hold all");
    e.actor = a.name;
    e.correlation_id = r->correlation_id;
    events_.publish(std::move(e));
  }
  return r;
}

Result<Accepted> FleetCommander::recall_all(const Actor& a) {
  auto r = rtl("all", a);
  if (r) {
    mission_ = MissionState::kRecalling;
    auto e = make_event("RecallAll", Severity::kWarn, "recall: all vehicles RTL");
    e.actor = a.name;
    e.correlation_id = r->correlation_id;
    events_.publish(std::move(e));
  }
  return r;
}

std::vector<fleet::VehicleView> FleetCommander::views() const {
  std::vector<fleet::VehicleView> out;
  for (const auto& v : fleet_.all()) out.push_back({&v->config(), v->telemetry(), v->link_state()});
  return out;
}

Result<uint32_t> FleetCommander::follow_route(RouteRequest r, const Actor& a0) {
  Actor a = a0;
  if (a.correlation_id.empty()) a.correlation_id = new_id("corr");
  const nlohmann::json params{{"waypoints", r.waypoints.size()}, {"on_end", std::string(to_string(r.on_end))},
                              {"acceptance_m", r.acceptance_m}, {"source", r.source}};
  const std::string target = r.vehicle;
  if (!routes_) return fail(ErrorCode::kServiceUnavailable, "route runner not attached");
  if (auto st = check_policy(Kind::kIntervention, a); !st) {
    audit("follow_route", target, a, params, st);
    return fail(std::move(st.error()));
  }
  r.actor = a.name;
  auto id = routes_->start(std::move(r));
  audit("follow_route", target, a, params, id ? ok() : Status{fail(id.error())});
  return id;
}

namespace {
template <class F>
Status route_action(RouteRunner* routes, F&& fn) {
  if (!routes) return fail(ErrorCode::kServiceUnavailable, "route runner not attached");
  return fn(*routes);
}
}  // namespace

Status FleetCommander::pause_route(uint32_t id, const Actor& a) {
  auto st = route_action(routes_, [&](RouteRunner& r) { return r.pause(id, a.name); });
  audit("pause_route", std::to_string(id), a, {}, st);
  return st;
}

Status FleetCommander::resume_route(uint32_t id, const Actor& a) {
  auto st = route_action(routes_, [&](RouteRunner& r) { return r.resume(id, a.name); });
  audit("resume_route", std::to_string(id), a, {}, st);
  return st;
}

Status FleetCommander::cancel_route(uint32_t id, const Actor& a) {
  auto st = route_action(routes_, [&](RouteRunner& r) { return r.cancel(id, a.name); });
  audit("cancel_route", std::to_string(id), a, {}, st);
  return st;
}

}  // namespace rs::app
