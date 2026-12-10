#include "rs/app/route_runner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include <fmt/format.h>

#include "rs/common/geo.hpp"

namespace rs::app {

using namespace std::chrono_literals;

namespace {
// Vertical tolerance for "reached": GUIDED holds altitude within about a metre; small acceptance radii must not
// make a waypoint unreachable vertically.
constexpr float kMinVerticalTolerance = 1.5f;
constexpr auto kRetryAfter = 1s;
constexpr auto kTick = 200ms;
// ArduCopter's default horizontal braking (WPNAV_ACCEL 250 cm/s^2), used to place the pause point.
constexpr double kBrakeAccel = 2.5;

double secs(Duration d) { return std::chrono::duration<double>(d).count(); }
}  // namespace

std::string_view to_string(RouteEnd e) {
  switch (e) {
    case RouteEnd::kHold: return "HOLD";
    case RouteEnd::kRtl: return "RTL";
    case RouteEnd::kLand: return "LAND";
  }
  return "?";
}

std::string_view to_string(RouteState s) {
  switch (s) {
    case RouteState::kActive: return "ACTIVE";
    case RouteState::kPaused: return "PAUSED";
    case RouteState::kDone: return "DONE";
    case RouteState::kAborted: return "ABORTED";
  }
  return "?";
}

RouteRunner::RouteRunner(fleet::FleetRegistry& fleet, IScheduler& sched, const Config& cfg, std::shared_ptr<ILogger> log,
                         IEventSink& events)
    : fleet_(fleet), sched_(sched), cfg_(cfg), log_(log->child({{"module", "routes"}})), events_(events) {
  timer_ = std::make_unique<PeriodicTimer>(sched_, kTick, [this] { tick(); });
}

int64_t RouteRunner::now_unix_ms() const {
  return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
}

std::optional<uint32_t> RouteRunner::route_of(uint8_t sysid) const {
  for (const auto& [id, r] : routes_) {
    if (r.sysid == sysid && (r.state == RouteState::kActive || r.state == RouteState::kPaused)) return id;
  }
  return std::nullopt;
}

Result<uint32_t> RouteRunner::start(RouteRequest req) {
  auto* v = fleet_.find(req.vehicle);
  if (!v) return fail(make_error(ErrorCode::kNotFound, "unknown vehicle").with("vehicle", req.vehicle));
  const auto& vc = v->config();
  if (req.waypoints.empty() || req.waypoints.size() > kMaxWaypoints) {
    return fail(make_error(ErrorCode::kInvalidArgument, "a route needs 1 to 500 waypoints")
                    .with("count", std::to_string(req.waypoints.size())));
  }
  if (!(req.acceptance_m >= 0.5f && req.acceptance_m <= 50.0f)) {
    return fail(ErrorCode::kInvalidArgument, "acceptance_m must be 0.5..50");
  }
  if (!(req.leg_timeout_s >= 10.0f && req.leg_timeout_s <= 1800.0f)) {
    return fail(ErrorCode::kInvalidArgument, "leg_timeout_s must be 10..1800");
  }
  const auto band = static_cast<float>(vc.band_m);
  for (size_t i = 0; i < req.waypoints.size(); ++i) {
    auto& w = req.waypoints[i];
    if (!std::isfinite(w.lat_deg) || !std::isfinite(w.lon_deg) || std::fabs(w.lat_deg) > 90 ||
        std::fabs(w.lon_deg) > 180 || !std::isfinite(w.alt_rel_m) || !(w.hold_s >= 0.0f && w.hold_s <= 600.0f)) {
      return fail(make_error(ErrorCode::kInvalidArgument, "waypoint has an invalid field").with("index", std::to_string(i)));
    }
    if (w.alt_rel_m <= 0.0f) w.alt_rel_m = band;
    if (w.alt_rel_m < 2.0f) {
      return fail(make_error(ErrorCode::kInvalidArgument, "waypoint altitude below 2 m (vehicle has no band?)")
                      .with("index", std::to_string(i)));
    }
    if (auto st = fleet::check_geofence({w.lat_deg, w.lon_deg}, w.alt_rel_m, cfg_.policy.geofence,
                                        cfg_.policy.failsafe.fence_margin_m);
        !st) {
      return fail(std::move(st.error()).with("index", std::to_string(i)));
    }
  }
  const auto t = v->telemetry();
  if (!t->armed || t->mode != "GUIDED") {
    return fail(make_error(ErrorCode::kConflict, "a route needs an armed vehicle in GUIDED (take off first)")
                    .with("vehicle", vc.callsign)
                    .with("mode", t->mode)
                    .with("armed", t->armed ? "true" : "false"));
  }
  if (busy_) {
    if (auto why = busy_(vc.id.sysid); !why.empty()) {
      return fail(make_error(ErrorCode::kConflict, why).with("vehicle", vc.callsign));
    }
  }
  const auto id = next_id_++;
  if (auto old = route_of(vc.id.sysid)) finish(routes_.at(*old), RouteState::kAborted, fmt::format("replaced by route {}", id), Severity::kInfo);

  RouteRow r;
  r.id = id;
  r.vehicle = vc.callsign;
  r.sysid = vc.id.sysid;
  r.waypoints = std::move(req.waypoints);
  r.on_end = req.on_end;
  r.acceptance_m = req.acceptance_m;
  r.leg_timeout_s = req.leg_timeout_s;
  r.source = std::move(req.source);
  r.actor = std::move(req.actor);
  r.created_unix_ms = r.updated_unix_ms = now_unix_ms();
  auto& row = routes_.emplace(id, std::move(r)).first->second;
  emit(row, "RouteStarted", Severity::kInfo,
       fmt::format("{} route {} started: {} waypoints, then {}", row.vehicle, id, row.waypoints.size(), to_string(row.on_end)),
       {{"waypoints", row.waypoints.size()}, {"on_end", std::string(to_string(row.on_end))}, {"source", row.source},
        {"actor", row.actor}});
  send_leg(row, *v);
  prune();
  return id;
}

Status RouteRunner::pause(uint32_t id, const std::string& actor) {
  auto it = routes_.find(id);
  if (it == routes_.end()) return fail(make_error(ErrorCode::kNotFound, "unknown route").with("route_id", std::to_string(id)));
  auto& r = it->second;
  if (r.state != RouteState::kActive) {
    return fail(make_error(ErrorCode::kConflict, "route is not active").with("state", std::string(to_string(r.state))));
  }
  auto* v = fleet_.find(VehicleId{r.sysid});
  if (!v) return fail(make_error(ErrorCode::kNotFound, "vehicle is gone").with("vehicle", r.vehicle));
  const auto t = v->telemetry();
  r.state = RouteState::kPaused;
  r.reason = fmt::format("paused by {}", actor);
  r.updated_unix_ms = now_unix_ms();
  r.leg_sent = false;
  r.arrived_at.reset();
  r.pause_settled = false;
  // Stop but stay in GUIDED, so resume needs no mode change. The target is the stopping point (position plus
  // braking distance along the velocity): a target at the current position would make a moving drone overshoot
  // and fly back.
  const double speed = std::hypot(t->vn_mps, t->ve_mps);
  const double brake_m = speed * speed / (2.0 * kBrakeAccel);
  const double k = speed > 0.1 ? brake_m / speed : 0.0;
  const auto stop = geo::offset({t->lat_deg, t->lon_deg}, t->ve_mps * k, t->vn_mps * k);
  v->goto_position({stop.lat_deg, stop.lon_deg, std::max(t->alt_rel_m, 2.0f)},
                   {actor, fmt::format("route-{}", id), vehicle::Priority::kMission}, nullptr);
  emit(r, "RoutePaused", Severity::kInfo, fmt::format("{} route {} paused at waypoint {}", r.vehicle, id, r.current + 1),
       {{"actor", actor}});
  return ok();
}

Status RouteRunner::resume(uint32_t id, const std::string& actor) {
  auto it = routes_.find(id);
  if (it == routes_.end()) return fail(make_error(ErrorCode::kNotFound, "unknown route").with("route_id", std::to_string(id)));
  auto& r = it->second;
  if (r.state != RouteState::kPaused) {
    return fail(make_error(ErrorCode::kConflict, "route is not paused").with("state", std::string(to_string(r.state))));
  }
  auto* v = fleet_.find(VehicleId{r.sysid});
  if (!v) return fail(make_error(ErrorCode::kNotFound, "vehicle is gone").with("vehicle", r.vehicle));
  r.state = RouteState::kActive;
  r.reason.clear();
  r.send_failures = 0;
  emit(r, "RouteResumed", Severity::kInfo, fmt::format("{} route {} resumed at waypoint {}", r.vehicle, id, r.current + 1),
       {{"actor", actor}});
  send_leg(r, *v);
  return ok();
}

Status RouteRunner::cancel(uint32_t id, const std::string& actor) {
  auto it = routes_.find(id);
  if (it == routes_.end()) return fail(make_error(ErrorCode::kNotFound, "unknown route").with("route_id", std::to_string(id)));
  auto& r = it->second;
  if (r.state == RouteState::kDone || r.state == RouteState::kAborted) {
    return fail(make_error(ErrorCode::kConflict, "route already ended").with("state", std::string(to_string(r.state))));
  }
  finish(r, RouteState::kAborted, fmt::format("cancelled by {}", actor), Severity::kInfo);
  return ok();
}

void RouteRunner::cancel_for(VehicleId id, const std::string& why) {
  if (auto rid = route_of(id.sysid)) finish(routes_.at(*rid), RouteState::kAborted, why, Severity::kInfo);
}

void RouteRunner::send_leg(RouteRow& r, vehicle::IVehicle& v) {
  const auto& w = r.waypoints.at(r.current);
  r.leg_sent = true;
  r.leg_started = sched_.now();
  r.arrived_at.reset();
  r.updated_unix_ms = now_unix_ms();
  const auto id = r.id;
  const auto leg = r.current;
  v.goto_position({w.lat_deg, w.lon_deg, w.alt_rel_m}, {r.actor, fmt::format("route-{}", id), vehicle::Priority::kMission},
                  [this, id, leg](Status st) {
                    if (st) return;
                    auto it = routes_.find(id);
                    if (it == routes_.end() || it->second.state != RouteState::kActive || it->second.current != leg) return;
                    auto& rr = it->second;
                    ++rr.send_failures;
                    rr.leg_sent = false;
                    rr.retry_at = sched_.now() + kRetryAfter;
                    log_->warn("route leg not sent", {{"vehicle", rr.vehicle}, {"route_id", std::to_string(id)},
                                                      {"error", st.error().describe()}});
                    if (rr.send_failures >= kMaxSendFailures) {
                      finish(rr, RouteState::kAborted, fmt::format("goto failed {} times: {}", rr.send_failures,
                                                                   st.error().message),
                             Severity::kWarn);
                    }
                  });
}

void RouteRunner::advance(RouteRow& r, vehicle::IVehicle& v) {
  emit(r, "RouteWaypointReached", Severity::kInfo,
       fmt::format("{} reached waypoint {}/{} of route {}", r.vehicle, r.current + 1, r.waypoints.size(), r.id),
       {{"index", r.current}});
  ++r.current;
  r.send_failures = 0;
  if (r.current < r.waypoints.size()) {
    send_leg(r, v);
    return;
  }
  const vehicle::CommandContext ctx{r.actor, fmt::format("route-{}", r.id), vehicle::Priority::kMission};
  if (r.on_end == RouteEnd::kRtl) v.return_to_launch(ctx, nullptr);
  if (r.on_end == RouteEnd::kLand) v.land(ctx, nullptr);
  finish(r, RouteState::kDone, fmt::format("completed, then {}", to_string(r.on_end)), Severity::kInfo);
}

void RouteRunner::finish(RouteRow& r, RouteState s, std::string reason, Severity sev) {
  r.state = s;
  r.reason = std::move(reason);
  r.updated_unix_ms = now_unix_ms();
  emit(r, s == RouteState::kDone ? "RouteCompleted" : "RouteAborted", sev,
       fmt::format("{} route {} {}: {}", r.vehicle, r.id, s == RouteState::kDone ? "done" : "aborted", r.reason),
       {{"index", r.current}, {"reason", r.reason}});
}

void RouteRunner::emit(const RouteRow& r, std::string type, Severity sev, std::string msg, nlohmann::json details) {
  auto e = make_event(std::move(type), sev, std::move(msg));
  e.vehicle = r.vehicle;
  e.correlation_id = fmt::format("route-{}", r.id);
  e.details = details.is_null() ? nlohmann::json::object() : std::move(details);
  e.details["route_id"] = r.id;
  log_->info(e.message, {{"vehicle", r.vehicle}, {"route_id", std::to_string(r.id)}, {"event", e.type}});
  events_.publish(std::move(e));
}

void RouteRunner::prune() {
  size_t finished = 0;
  for (const auto& [id, r] : routes_) finished += (r.state == RouteState::kDone || r.state == RouteState::kAborted);
  for (auto it = routes_.begin(); it != routes_.end() && finished > kKeepFinished;) {
    if (it->second.state == RouteState::kDone || it->second.state == RouteState::kAborted) {
      it = routes_.erase(it);
      --finished;
    } else {
      ++it;
    }
  }
}

void RouteRunner::tick() {
  const auto now = sched_.now();
  for (auto& [id, r] : routes_) {
    if (r.state != RouteState::kActive && r.state != RouteState::kPaused) continue;
    auto* v = fleet_.find(VehicleId{r.sysid});
    if (!v) {
      finish(r, RouteState::kAborted, "vehicle removed", Severity::kWarn);
      continue;
    }
    const auto t = v->telemetry();
    if (!t->armed) {
      finish(r, RouteState::kAborted, "vehicle disarmed", Severity::kWarn);
      continue;
    }
    if (t->mode != "GUIDED") {
      finish(r, RouteState::kAborted, fmt::format("vehicle left GUIDED (now {})", t->mode), Severity::kWarn);
      continue;
    }
    if (r.state == RouteState::kPaused) {
      // The braking estimate is short when the vehicle was still accelerating (jerk limits, telemetry lag):
      // anchor the hold where it actually stopped instead of letting it fly back to the estimate.
      if (!r.pause_settled && t->has_position && std::hypot(t->vn_mps, t->ve_mps) < kSettledSpeed) {
        r.pause_settled = true;
        v->goto_position({t->lat_deg, t->lon_deg, std::max(t->alt_rel_m, 2.0f)},
                         {r.actor, fmt::format("route-{}", r.id), vehicle::Priority::kMission}, nullptr);
      }
      continue;
    }
    const auto& w = r.waypoints.at(r.current);
    if (t->has_position) r.distance_to_next_m = geo::distance_m({t->lat_deg, t->lon_deg}, {w.lat_deg, w.lon_deg});
    if (!r.leg_sent) {
      if (now >= r.retry_at) send_leg(r, *v);
      continue;
    }
    const bool inside = t->has_position && r.distance_to_next_m <= r.acceptance_m &&
                        std::fabs(t->alt_rel_m - w.alt_rel_m) <= std::max(kMinVerticalTolerance, r.acceptance_m);
    if (inside && !r.arrived_at) r.arrived_at = now;
    if (r.arrived_at && secs(now - *r.arrived_at) >= w.hold_s) {
      advance(r, *v);
      continue;
    }
    if (!r.arrived_at && secs(now - r.leg_started) > r.leg_timeout_s) {
      v->hold({r.actor, fmt::format("route-{}", r.id), vehicle::Priority::kSafety}, nullptr);
      finish(r, RouteState::kAborted,
             fmt::format("leg to waypoint {} took over {:.0f} s; holding", r.current + 1, r.leg_timeout_s), Severity::kWarn);
    }
  }
}

}  // namespace rs::app
