#include "rs/safety/failsafe.hpp"

#include <fmt/format.h>

namespace rs::safety {

using namespace std::chrono_literals;

std::string_view to_string(SafetyAction a) {
  switch (a) {
    case SafetyAction::kNone: return "NONE";
    case SafetyAction::kHold: return "HOLD";
    case SafetyAction::kRtl: return "RTL";
    case SafetyAction::kLand: return "LAND";
  }
  return "?";
}

std::string_view to_string(InjectedFailsafe f) {
  switch (f) {
    case InjectedFailsafe::kBatteryLow: return "BATTERY_LOW";
    case InjectedFailsafe::kBatteryCritical: return "BATTERY_CRITICAL";
    case InjectedFailsafe::kGeofenceBreach: return "GEOFENCE_BREACH";
    case InjectedFailsafe::kGpsLoss: return "GPS_LOSS";
  }
  return "?";
}

namespace {

class BatteryRule final : public IFailsafeRule {
 public:
  explicit BatteryRule(const FailsafePolicy& p) : p_(p) {}
  std::string_view name() const override { return "battery"; }
  std::optional<Trigger> evaluate(const RuleInput& in) override {
    const auto& t = in.view.telem;
    if (!in.airborne || !t || t->battery_pct < 0) return std::nullopt;
    if (t->battery_pct <= p_.critical_battery_pct) {
      return Trigger{SafetyAction::kLand, "battery", fmt::format("battery critical {}%", t->battery_pct)};
    }
    if (t->battery_pct <= p_.low_battery_pct) {
      return Trigger{SafetyAction::kRtl, "battery", fmt::format("battery low {}%", t->battery_pct)};
    }
    return std::nullopt;
  }

 private:
  const FailsafePolicy& p_;
};

class GeofenceRule final : public IFailsafeRule {
 public:
  GeofenceRule(const GeofencePolicy& f, const FailsafePolicy& p) : f_(f), p_(p) {}
  std::string_view name() const override { return "geofence"; }
  std::optional<Trigger> evaluate(const RuleInput& in) override {
    const auto& t = in.view.telem;
    if (!in.airborne || !t || !t->has_position) return std::nullopt;
    if (t->alt_rel_m > f_.max_alt_m + p_.fence_margin_m) {
      return Trigger{SafetyAction::kRtl, "geofence", fmt::format("altitude {:.1f} m above ceiling", t->alt_rel_m)};
    }
    if (!f_.polygon.empty() && !geo::contains(f_.polygon, {t->lat_deg, t->lon_deg})) {
      return Trigger{SafetyAction::kRtl, "geofence", "outside geofence polygon"};
    }
    return std::nullopt;
  }

 private:
  const GeofencePolicy& f_;
  const FailsafePolicy& p_;
};

class GpsRule final : public IFailsafeRule {
 public:
  explicit GpsRule(const HealthPolicy& p) : p_(p) {}
  std::string_view name() const override { return "gps"; }
  std::optional<Trigger> evaluate(const RuleInput& in) override {
    const auto& t = in.view.telem;
    if (!in.airborne || !t) return std::nullopt;
    if (t->gps_fix < 3) return Trigger{SafetyAction::kLand, "gps", fmt::format("GPS fix lost (fix={})", t->gps_fix)};
    // u-blox without RTK: poor HDOP alone is a HOLD (stop moving, wait), not a landing.
    if (t->hdop > 2 * p_.max_hdop) return Trigger{SafetyAction::kHold, "gps", fmt::format("hdop {:.2f}", t->hdop)};
    return std::nullopt;
  }

 private:
  const HealthPolicy& p_;
};

class LinkLossRule final : public IFailsafeRule {
 public:
  explicit LinkLossRule(double s) : after_s_(s) {}
  std::string_view name() const override { return "link"; }
  std::optional<Trigger> evaluate(const RuleInput& in) override {
    // Rules are shared by all vehicles: per-vehicle state is keyed by sysid.
    const uint8_t id = in.view.config ? in.view.config->id.sysid : 0;
    if (in.view.link != comms::CompositeLinkState::kNoLink || !in.airborne) {
      since_.erase(id);
      return std::nullopt;
    }
    const TimePoint since = since_.try_emplace(id, in.now).first->second;
    if (std::chrono::duration<double>(in.now - since).count() < after_s_) return std::nullopt;
    return Trigger{SafetyAction::kNone, "link", "no link to airborne vehicle; on-board FS_GCS is in charge"};
  }

 private:
  double after_s_;
  std::map<uint8_t, TimePoint> since_;
};

}  // namespace

std::unique_ptr<IFailsafeRule> make_battery_rule(const FailsafePolicy& p) { return std::make_unique<BatteryRule>(p); }
std::unique_ptr<IFailsafeRule> make_geofence_rule(const GeofencePolicy& f, const FailsafePolicy& p) {
  return std::make_unique<GeofenceRule>(f, p);
}
std::unique_ptr<IFailsafeRule> make_gps_rule(const HealthPolicy& p) { return std::make_unique<GpsRule>(p); }
std::unique_ptr<IFailsafeRule> make_link_loss_rule(double s) { return std::make_unique<LinkLossRule>(s); }

void VehicleSafetyActuator::execute(vehicle::IVehicle& v, SafetyAction a, const std::string& reason) {
  vehicle::CommandContext ctx{"failsafe", new_id("fs"), vehicle::Priority::kSafety};
  (void)reason;
  switch (a) {
    case SafetyAction::kHold: v.hold(ctx, nullptr); break;
    case SafetyAction::kRtl: v.return_to_launch(ctx, nullptr); break;
    case SafetyAction::kLand: v.land(ctx, nullptr); break;
    case SafetyAction::kNone: break;
  }
}

FailsafeSupervisor::FailsafeSupervisor(const fleet::FleetRegistry& fleet, comms::ICommsPipeline& pipe,
                                       IScheduler& sched, const PolicyConfig& pol, ISafetyActuator& act,
                                       std::shared_ptr<ILogger> log, IEventSink& events)
    : fleet_(fleet), pipe_(pipe), sched_(sched), pol_(pol), act_(act), log_(log->child({{"module", "failsafe"}})),
      events_(events), enabled_(pol.failsafe.enabled) {}

void FailsafeSupervisor::start() {
  const double hz = pol_.failsafe.eval_hz > 0 ? pol_.failsafe.eval_hz : 10.0;
  timer_ = std::make_unique<PeriodicTimer>(
      sched_, std::chrono::duration_cast<Duration>(std::chrono::duration<double>(1.0 / hz)), [this] { evaluate(); });
}

RuleInput FailsafeSupervisor::make_input(vehicle::IVehicle& v, State& st, TimePoint now) const {
  RuleInput in;
  in.now = now;
  in.view.config = &v.config();
  in.view.link = v.link_state();
  auto t = std::make_shared<vehicle::Telemetry>(*v.telemetry());
  std::erase_if(st.injections, [&](const Injection& i) { return now >= i.until; });
  for (const auto& inj : st.injections) {
    switch (inj.kind) {
      case InjectedFailsafe::kBatteryLow: t->battery_pct = static_cast<int>(pol_.failsafe.low_battery_pct) - 1; break;
      case InjectedFailsafe::kBatteryCritical: t->battery_pct = static_cast<int>(pol_.failsafe.critical_battery_pct) - 1; break;
      case InjectedFailsafe::kGeofenceBreach: t->alt_rel_m = static_cast<float>(pol_.geofence.max_alt_m + pol_.failsafe.fence_margin_m + 10); break;
      case InjectedFailsafe::kGpsLoss: t->gps_fix = 1; break;
    }
  }
  // Airborne is judged on real telemetry (an injected altitude must not make a parked drone "airborne").
  in.airborne = v.telemetry()->armed && v.telemetry()->alt_rel_m > pol_.deconfliction.airborne_alt_m;
  in.view.telem = std::move(t);
  return in;
}

void FailsafeSupervisor::evaluate() {
  if (!enabled_) return;
  const TimePoint now = sched_.now();
  for (const auto& vp : fleet_.all()) {
    auto& v = *vp;
    State& st = state_[v.config().id.sysid];
    const auto real = v.telemetry();
    if (!real->armed && st.level != SafetyAction::kNone) {
      log_->info("vehicle disarmed: failsafe level reset", {{"vehicle", v.config().callsign}});
      st.level = SafetyAction::kNone;
      st.last_rule.clear();
    }
    const RuleInput in = make_input(v, st, now);
    std::optional<Trigger> worst;
    for (auto& r : rules_) {
      auto t = r->evaluate(in);
      const std::string rn(r->name());
      if (t && t->action == SafetyAction::kNone) {
        if (!st.alerted[rn]) {
          st.alerted[rn] = true;
          auto e = make_event("FailsafeAlert", Severity::kError, fmt::format("{}: {}", v.config().callsign, t->reason));
          e.vehicle = v.config().callsign;
          e.actor = "failsafe";
          e.details = {{"rule", rn}};
          events_.publish(std::move(e));
        }
        continue;
      }
      if (!t) {
        st.alerted[rn] = false;
        continue;
      }
      if (!worst || t->action > worst->action) worst = t;
    }
    if (!worst || worst->action <= st.level) continue;  // monotonic: never downgrade, never repeat
    const SafetyAction prev = st.level;
    st.level = worst->action;
    st.last_rule = worst->rule;
    auto e = make_event("FailsafeTriggered", Severity::kCritical,
                        fmt::format("{} failsafe {} -> {}: {}", v.config().callsign, to_string(prev),
                                    to_string(worst->action), worst->reason));
    e.vehicle = v.config().callsign;
    e.actor = "failsafe";
    e.details = {{"rule", worst->rule}, {"action", to_string(worst->action)}, {"from", to_string(prev)},
                 {"reason", worst->reason}, {"injected", !st.injections.empty()}};
    events_.publish(std::move(e));
    log_->critical("failsafe triggered", {{"vehicle", v.config().callsign}, {"action", std::string(to_string(worst->action))},
                                          {"rule", worst->rule}, {"reason", worst->reason}});
    act_.execute(v, worst->action, worst->reason);
  }
}

Status FailsafeSupervisor::inject(std::string_view vehicle, InjectedFailsafe f, Duration duration, std::string actor) {
  auto vs = fleet_.resolve(vehicle);
  if (!vs) return fail(vs.error());
  if (duration <= Duration::zero() || duration > 600s) {
    return fail(make_error(ErrorCode::kInvalidArgument, "injection duration must be in (0, 600] s"));
  }
  for (auto* v : *vs) {
    state_[v->config().id.sysid].injections.push_back({f, sched_.now() + duration});
    auto e = make_event("FailsafeInjected", Severity::kWarn,
                        fmt::format("{} injected {} for {:.0f} s", v->config().callsign, to_string(f),
                                    std::chrono::duration<double>(duration).count()));
    e.vehicle = v->config().callsign;
    e.actor = actor;
    e.details = {{"kind", to_string(f)}};
    events_.publish(std::move(e));
  }
  return ok();
}

Status FailsafeSupervisor::clear(std::string_view vehicle, std::string actor) {
  auto vs = fleet_.resolve(vehicle.empty() ? "all" : vehicle);
  if (!vs) return fail(vs.error());
  for (auto* v : *vs) {
    auto& st = state_[v->config().id.sysid];
    st = State{};
    auto e = make_event("FailsafesCleared", Severity::kWarn, fmt::format("{} failsafes cleared", v->config().callsign));
    e.vehicle = v->config().callsign;
    e.actor = actor;
    events_.publish(std::move(e));
  }
  return ok();
}

SafetyAction FailsafeSupervisor::level(VehicleId id) const {
  auto it = state_.find(id.sysid);
  return it == state_.end() ? SafetyAction::kNone : it->second.level;
}

nlohmann::json FailsafeSupervisor::dump() const {
  nlohmann::json j = {{"enabled", enabled_}, {"vehicles", nlohmann::json::object()}};
  for (const auto& [sysid, st] : state_) {
    nlohmann::json inj = nlohmann::json::array();
    for (const auto& i : st.injections) inj.push_back(to_string(i.kind));
    j["vehicles"][std::to_string(sysid)] = {{"level", to_string(st.level)}, {"rule", st.last_rule}, {"injections", inj}};
  }
  return j;
}

}  // namespace rs::safety
