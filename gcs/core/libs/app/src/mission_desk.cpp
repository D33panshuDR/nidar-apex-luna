#include "rs/app/mission_desk.hpp"

#include <chrono>
#include <cmath>

#include <fmt/format.h>

namespace rs::app {

using namespace std::chrono_literals;

std::string_view to_string(DeliveryPhase p) {
  switch (p) {
    case DeliveryPhase::kIdle: return "IDLE";
    case DeliveryPhase::kAccepted: return "ACCEPTED";
    case DeliveryPhase::kTakeoff: return "TAKEOFF";
    case DeliveryPhase::kTransit: return "TRANSIT";
    case DeliveryPhase::kDescend: return "DESCEND";
    case DeliveryPhase::kReleasing: return "RELEASING";
    case DeliveryPhase::kReleased: return "RELEASED";
    case DeliveryPhase::kConfirmed: return "CONFIRMED";
    case DeliveryPhase::kClimbing: return "CLIMBING";
    case DeliveryPhase::kReturning: return "RETURNING";
    case DeliveryPhase::kDone: return "DONE";
    case DeliveryPhase::kAborted: return "ABORTED";
    case DeliveryPhase::kRejected: return "REJECTED";
    case DeliveryPhase::kPending: return "PENDING";
    case DeliveryPhase::kUnanswered: return "UNANSWERED";
  }
  return "?";
}

std::string_view delivery_reason_name(uint8_t r) {
  static constexpr std::string_view kNames[] = {"",        "BUSY",           "NO_KITS",        "NOT_READY",
                                                "TIMEOUT", "EXPIRED",        "OPERATOR_ABORT", "RELEASE_FAILED",
                                                "FC_FAILSAFE", "ARM_FAILED"};
  return r < std::size(kNames) ? kNames[r] : "UNKNOWN";
}

bool is_final(DeliveryPhase p) {
  return p == DeliveryPhase::kDone || p == DeliveryPhase::kRejected || p == DeliveryPhase::kUnanswered ||
         p == DeliveryPhase::kIdle;
}

namespace {
DeliveryPhase phase_from_wire(uint8_t v) {
  return v <= static_cast<uint8_t>(DeliveryPhase::kRejected) ? static_cast<DeliveryPhase>(v) : DeliveryPhase::kIdle;
}
constexpr int32_t to_e7(double deg) { return static_cast<int32_t>(std::lround(deg * 1e7)); }
}  // namespace

MissionDesk::MissionDesk(comms::ICommsPipeline& pipe, IScheduler& sched, const fleet::FleetRegistry& fleet,
                         const GeofencePolicy& geofence, double fence_margin_m, uint8_t gcs_sysid, uint8_t gcs_compid,
                         std::shared_ptr<ILogger> log, IEventSink& events)
    : pipe_(pipe), sched_(sched), fleet_(fleet), fence_(geofence), fence_margin_m_(fence_margin_m), sysid_(gcs_sysid),
      compid_(gcs_compid), log_(log->child({{"module", "mission_desk"}})), events_(events) {
  subs_.push_back(pipe_.subscribe({{}, {MAVLINK_MSG_ID_RS_TARGET_REPORT}},
                                  [this](const comms::InboundMessage& m) { on_target_report(m); }));
  subs_.push_back(pipe_.subscribe({{}, {MAVLINK_MSG_ID_RS_DELIVERY_STATUS}},
                                  [this](const comms::InboundMessage& m) { on_delivery_status(m); }));
  subs_.push_back(pipe_.subscribe({{}, {MAVLINK_MSG_ID_RS_MODULE_STATUS}},
                                  [this](const comms::InboundMessage& m) { on_module_status(m); }));
  timer_ = std::make_unique<PeriodicTimer>(sched_, 1s, [this] { tick(); });
}

int64_t MissionDesk::now_unix_ms() const {
  return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
}

std::string MissionDesk::callsign(uint8_t sysid) const {
  const auto* v = fleet_.find(VehicleId{sysid});
  return v ? v->config().callsign : fmt::format("sysid{}", sysid);
}

std::optional<ModuleRow> MissionDesk::module(uint8_t sysid) const {
  auto it = modules_.find(sysid);
  if (it == modules_.end()) return std::nullopt;
  return it->second;
}

// ---------------------------------------------------------------- scouts -> GCS
void MissionDesk::on_target_report(const comms::InboundMessage& in) {
  mavlink_rs_target_report_t r;
  mavlink_msg_rs_target_report_decode(&in.msg, &r);
  TargetReportRow row{callsign(in.msg.sysid), in.msg.sysid, r.track_id, r.report_seq, r.lat / 1e7, r.lon / 1e7,
                      r.sigma_cm / 100.0f, r.confidence / 100.0f, r.n_obs, r.multiplicity,
                      static_cast<int64_t>(r.observed_unix_us / 1000), now_unix_ms()};
  // Idempotent on (sysid, report_seq): a re-sent report is acknowledged again but not re-published.
  bool dup = false;
  for (const auto& x : reports_) dup = dup || (x.sysid == row.sysid && x.report_seq == row.report_seq);
  mavlink_message_t ack;
  mavlink_msg_rs_target_ack_pack(sysid_, compid_, &ack, r.report_seq, 0, in.msg.sysid, 1 /*REPORTED*/, 0);
  (void)pipe_.send({in.msg.sysid}, ack, {comms::MessageClass::kResponse, 2000ms, false, {}});
  if (dup) return;
  reports_.push_back(row);
  while (reports_.size() > kMaxReports) reports_.pop_front();
  auto e = make_event("TargetReported", Severity::kInfo,
                      fmt::format("{} reports track {} at {:.6f},{:.6f} (sigma {:.1f} m, n={}, conf {:.0f}%)", row.scout,
                                  row.track_id, row.lat, row.lon, row.sigma_m, row.n_obs, row.confidence * 100));
  e.vehicle = row.scout;
  e.details = {{"sysid", row.sysid}, {"track_id", row.track_id}, {"report_seq", row.report_seq}, {"lat", row.lat},
               {"lon", row.lon}, {"sigma_m", row.sigma_m}, {"confidence", row.confidence}, {"n_obs", row.n_obs},
               {"multiplicity", row.multiplicity}, {"observed_unix_ms", row.observed_unix_ms}};
  events_.publish(std::move(e));
}

// ---------------------------------------------------------------- targets (from rs_mission)
Status MissionDesk::upsert_target(TargetRow t, const std::string& actor) {
  if (t.id == 0) return fail(ErrorCode::kInvalidArgument, "target id must be > 0");
  if (!(std::abs(t.lat) <= 90.0 && std::abs(t.lon) <= 180.0)) return fail(ErrorCode::kInvalidArgument, "bad coordinates");
  t.updated_unix_ms = now_unix_ms();
  auto it = targets_.find(t.id);
  const bool changed = it == targets_.end() || it->second.status != t.status;
  if (it != targets_.end() && t.task_id == 0) t.task_id = it->second.task_id;
  targets_[t.id] = t;
  if (changed) {
    auto e = make_event("TargetUpdated", Severity::kInfo,
                        fmt::format("target {} {} at {:.6f},{:.6f}{}", t.id, t.status, t.lat, t.lon,
                                    t.note.empty() ? "" : " (" + t.note + ")"));
    e.actor = actor;
    e.correlation_id = fmt::format("tgt-{}", t.id);
    e.details = {{"target_id", t.id}, {"status", t.status}, {"lat", t.lat}, {"lon", t.lon}, {"sigma_m", t.sigma_m},
                 {"n_obs", t.n_obs}, {"confidence", t.confidence}, {"note", t.note}};
    events_.publish(std::move(e));
  }
  return ok();
}

void MissionDesk::set_auto_dispatch(bool on, const std::string& actor) {
  if (on == auto_dispatch_) return;
  auto_dispatch_ = on;
  auto e = make_event("AutoDispatchChanged", Severity::kWarn, on ? "automatic dispatch ON" : "automatic dispatch OFF");
  e.actor = actor;
  e.details = {{"auto", on}};
  events_.publish(std::move(e));
}

std::optional<uint32_t> MissionDesk::active_task(uint8_t sysid) const {
  for (const auto& [id, t] : tasks_) {
    if (t.sysid == sysid && !is_final(t.phase)) return id;
  }
  return std::nullopt;
}

// ---------------------------------------------------------------- GCS -> delivery drones
Result<uint32_t> MissionDesk::dispatch(const DispatchRequest& r) {
  const auto* v = fleet_.find(r.vehicle);
  if (!v) return fail(make_error(ErrorCode::kNotFound, "unknown vehicle").with("vehicle", r.vehicle));
  const auto& vc = v->config();
  if (vc.role != VehicleRole::kDelivery) {
    return fail(make_error(ErrorCode::kInvalidArgument, "not a delivery drone").with("vehicle", vc.callsign));
  }
  if (const auto id = active_task(vc.id.sysid)) {
    return fail(make_error(ErrorCode::kConflict, "vehicle already has a task")
                    .with("vehicle", vc.callsign)
                    .with("task_id", std::to_string(*id)));
  }
  if (const auto rid = route_of_ ? route_of_(vc.id.sysid) : std::nullopt) {
    return fail(make_error(ErrorCode::kConflict, "vehicle is flying a route; cancel it first")
                    .with("vehicle", vc.callsign)
                    .with("route_id", std::to_string(*rid)));
  }
  if (!(r.drop_alt_m >= 2.0f && r.drop_alt_m <= 30.0f)) {
    return fail(make_error(ErrorCode::kInvalidArgument, "drop altitude must be 2..30 m"));
  }
  if (auto st = fleet::check_start_position(*v->telemetry(), fence_, fence_margin_m_); !st) {
    return fail(std::move(st.error()));  // rs_air takes off by itself once it has the task
  }
  if (auto st = fleet::check_geofence({r.lat, r.lon}, static_cast<float>(vc.band_m), fence_, fence_margin_m_); !st) {
    return fail(std::move(st.error()));
  }
  TaskRow t;
  t.task_id = next_task_++;
  t.target_id = r.target_id;
  t.vehicle = vc.callsign;
  t.sysid = vc.id.sysid;
  t.lat = r.lat;
  t.lon = r.lon;
  t.drop_alt_m = r.drop_alt_m;
  t.cruise_alt_m = static_cast<float>(vc.band_m);
  t.expiry_s = r.expiry_s;
  t.actor = r.actor;
  t.created_unix_ms = t.updated_unix_ms = now_unix_ms();
  t.history.emplace_back("PENDING", t.created_unix_ms);
  auto& row = tasks_[t.task_id] = std::move(t);
  if (auto tg = targets_.find(r.target_id); tg != targets_.end()) tg->second.task_id = row.task_id;
  send_task(row, false);
  auto e = make_event("DeliveryDispatched", Severity::kInfo,
                      fmt::format("task {}: {} -> target {} at {:.6f},{:.6f}", row.task_id, row.vehicle, row.target_id,
                                  row.lat, row.lon));
  e.vehicle = row.vehicle;
  e.actor = r.actor;
  e.correlation_id = fmt::format("task-{}", row.task_id);
  e.details = {{"task_id", row.task_id}, {"target_id", row.target_id}, {"lat", row.lat}, {"lon", row.lon},
               {"drop_alt_m", row.drop_alt_m}, {"cruise_alt_m", row.cruise_alt_m}, {"expiry_s", row.expiry_s}};
  events_.publish(std::move(e));
  return row.task_id;
}

Status MissionDesk::abort(uint32_t task_id, const std::string& actor) {
  auto it = tasks_.find(task_id);
  if (it == tasks_.end()) return fail(make_error(ErrorCode::kNotFound, "unknown task").with("task_id", std::to_string(task_id)));
  auto& t = it->second;
  if (is_final(t.phase)) return fail(make_error(ErrorCode::kConflict, "task already finished").with("phase", std::string(to_string(t.phase))));
  t.abort_requested = true;
  t.send_attempts = 0;
  send_task(t, true);
  auto e = make_event("DeliveryAbortRequested", Severity::kWarn, fmt::format("task {}: abort requested", task_id));
  e.vehicle = t.vehicle;
  e.actor = actor;
  e.correlation_id = fmt::format("task-{}", task_id);
  e.details = {{"task_id", task_id}, {"target_id", t.target_id}};
  events_.publish(std::move(e));
  return ok();
}

void MissionDesk::send_task(TaskRow& t, bool abort) {
  mavlink_message_t m;
  mavlink_msg_rs_delivery_task_pack(sysid_, compid_, &m, t.task_id, to_e7(t.lat), to_e7(t.lon),
                                    static_cast<uint16_t>(t.target_id),
                                    static_cast<uint16_t>(std::lround(t.drop_alt_m * 10)),
                                    static_cast<uint16_t>(std::lround(t.cruise_alt_m * 10)), t.expiry_s, t.sysid, 255,
                                    abort ? 1 : 0);
  ++t.send_attempts;
  const auto cls = abort ? comms::MessageClass::kSafetyCommand : comms::MessageClass::kTaskCommand;
  if (auto r = pipe_.send({t.sysid}, m, {cls, 2000ms, false, fmt::format("task-{}", t.task_id)}); !r) {
    log_->warn("delivery task send failed", {{"task_id", std::to_string(t.task_id)}, {"error", r.error().describe()}});
  }
}

std::optional<ModuleWant> MissionDesk::module_want(uint8_t sysid) const {
  auto it = module_want_.find(sysid);
  if (it == module_want_.end()) return std::nullopt;
  return it->second;
}

Status MissionDesk::set_survey(const std::string& vehicle, bool on, const std::string& actor) {
  const auto* v = fleet_.find(vehicle);
  if (!v) return fail(make_error(ErrorCode::kNotFound, "unknown vehicle").with("vehicle", vehicle));
  const auto& vc = v->config();
  if (vc.role != VehicleRole::kScout) {
    return fail(make_error(ErrorCode::kInvalidArgument, "not a scout: only scouts have a survey pipeline")
                    .with("vehicle", vc.callsign));
  }
  ModuleWant w;
  w.enable = on;
  w.seq = next_module_seq_++;
  w.actor = actor;
  w.since_unix_ms = now_unix_ms();
  auto e = make_event("SurveyCommand", Severity::kWarn,
                      fmt::format("{}: survey pipeline {} requested by {}", vc.callsign, on ? "START" : "STOP", actor));
  e.vehicle = vc.callsign;
  e.correlation_id = fmt::format("module-{}", w.seq);
  e.details = {{"enable", on}, {"cmd_seq", w.seq}, {"actor", actor}};
  events_.publish(std::move(e));
  auto& slot = module_want_[vc.id.sysid] = w;
  send_module_command(vc.id.sysid, slot);
  return ok();
}

void MissionDesk::send_module_command(uint8_t sysid, ModuleWant& w) {
  mavlink_message_t m;
  mavlink_msg_rs_module_command_pack(sysid_, compid_, &m, w.seq, sysid, 1 /*survey pipeline*/, w.enable ? 1 : 0);
  ++w.send_attempts;
  if (auto r = pipe_.send({sysid}, m, {comms::MessageClass::kTaskCommand, 2000ms, false, fmt::format("module-{}", w.seq)}); !r) {
    // The link is down: keep the command, the next tick tries again. Silent after the first failures to keep logs usable.
    if (w.send_attempts <= 3 || w.send_attempts % 60 == 0) {
      log_->warn("module command send failed (will keep retrying)",
                 {{"sysid", std::to_string(sysid)}, {"attempts", std::to_string(w.send_attempts)}, {"error", r.error().describe()}});
    }
  }
}

void MissionDesk::tick() {
  // Unconfirmed module commands: re-sent every second, no give-up, until the drone reports the requested state.
  for (auto& [sysid, w] : module_want_) {
    if (!w.confirmed) send_module_command(sysid, w);
  }
  for (auto& [id, t] : tasks_) {
    const bool waiting_start = t.phase == DeliveryPhase::kPending;
    const bool waiting_abort = t.abort_requested && !is_final(t.phase) && t.phase != DeliveryPhase::kAborted &&
                               t.phase != DeliveryPhase::kReturning;
    if (!waiting_start && !waiting_abort) continue;
    if (t.send_attempts >= kMaxSendAttempts) {
      if (waiting_start) {
        t.phase = DeliveryPhase::kUnanswered;
        t.updated_unix_ms = now_unix_ms();
        t.history.emplace_back("UNANSWERED", t.updated_unix_ms);
      }
      t.abort_requested = false;
      auto e = make_event("DeliveryUnanswered", Severity::kError,
                          fmt::format("task {}: {} did not answer {} after {} attempts (is rs_air running?)", id,
                                      t.vehicle, waiting_start ? "the task" : "the abort", kMaxSendAttempts));
      e.vehicle = t.vehicle;
      e.correlation_id = fmt::format("task-{}", id);
      e.details = {{"task_id", id}, {"target_id", t.target_id}};
      events_.publish(std::move(e));
      continue;
    }
    send_task(t, waiting_abort);
  }
}

void MissionDesk::on_delivery_status(const comms::InboundMessage& in) {
  mavlink_rs_delivery_status_t s;
  mavlink_msg_rs_delivery_status_decode(&in.msg, &s);
  auto it = tasks_.find(s.task_id);
  if (it == tasks_.end() || it->second.sysid != in.msg.sysid) {
    if (s.task_id != 0) log_->debug("status for unknown task", {{"task_id", std::to_string(s.task_id)}});
    return;
  }
  auto& t = it->second;
  t.kits_mask = s.kits;
  const DeliveryPhase p = phase_from_wire(s.phase);
  const std::string reason(delivery_reason_name(s.reason));
  if (p == t.phase && reason == t.reason) return;  // periodic repeat
  t.phase = p;
  t.reason = reason;
  t.updated_unix_ms = now_unix_ms();
  t.history.emplace_back(std::string(to_string(p)), t.updated_unix_ms);
  const bool bad = p == DeliveryPhase::kAborted || p == DeliveryPhase::kRejected;
  auto e = make_event("DeliveryPhase", bad ? Severity::kWarn : Severity::kInfo,
                      fmt::format("task {}: {} {}{}", t.task_id, t.vehicle, to_string(p), reason.empty() ? "" : " (" + reason + ")"));
  e.vehicle = t.vehicle;
  e.correlation_id = fmt::format("task-{}", t.task_id);
  e.details = {{"task_id", t.task_id}, {"target_id", t.target_id}, {"phase", std::string(to_string(p))},
               {"reason", reason}, {"kits_mask", s.kits}};
  events_.publish(std::move(e));
}

void MissionDesk::on_module_status(const comms::InboundMessage& in) {
  mavlink_rs_module_status_t s;
  mavlink_msg_rs_module_status_decode(&in.msg, &s);
  auto& m = modules_[in.msg.sysid];
  const bool first = m.sysid == 0;
  const uint8_t old_health = m.health;
  const uint8_t old_state = m.state;
  m = {in.msg.sysid, s.role, s.health, s.state, s.uptime_s, s.version, sched_.now()};
  if (s.role == 1) {  // survey drone: state bit 0 = pipeline switched on, bit 1 = its process is running
    auto it = module_want_.find(in.msg.sysid);
    if (it != module_want_.end() && !it->second.confirmed && ((s.state & 1) != 0) == it->second.enable) {
      it->second.confirmed = true;
      auto e = make_event("SurveyPipeline", Severity::kInfo,
                          fmt::format("{}: survey pipeline {} confirmed by the drone after {} sends", callsign(in.msg.sysid),
                                      it->second.enable ? "ON" : "OFF", it->second.send_attempts));
      e.vehicle = callsign(in.msg.sysid);
      e.correlation_id = fmt::format("module-{}", it->second.seq);
      e.details = {{"enable", it->second.enable}, {"cmd_seq", it->second.seq}, {"attempts", it->second.send_attempts}};
      events_.publish(std::move(e));
    } else if (!first && (old_state & 3) != (s.state & 3) &&
               (it == module_want_.end() || it->second.confirmed)) {
      // The drone changed on its own: rebooted (back to the starting state), or the pipeline crashed or came back.
      auto e = make_event("SurveyPipeline", Severity::kWarn,
                          fmt::format("{}: survey pipeline state changed on the drone: {}{}", callsign(in.msg.sysid),
                                      (s.state & 1) ? "ON" : "OFF", (s.state & 2) ? ", running" : ", not running"));
      e.vehicle = callsign(in.msg.sysid);
      e.details = {{"state", s.state}, {"uptime_s", s.uptime_s}};
      events_.publish(std::move(e));
    }
  }
  if (first || old_health != s.health) {
    auto e = make_event("ModuleHealth", Severity::kInfo,
                        fmt::format("{} rs_air health {:#04x} (fc {}, gcs {}, detector {}, payload {})", callsign(in.msg.sysid),
                                    s.health, (s.health & 1) ? "ok" : "NO", (s.health & 2) ? "ok" : "NO",
                                    (s.health & 4) ? "ok" : "-", (s.health & 8) ? "ok" : "-"));
    e.vehicle = callsign(in.msg.sysid);
    e.details = {{"health", s.health}, {"role", s.role}, {"uptime_s", s.uptime_s}, {"version", s.version}};
    events_.publish(std::move(e));
  }
}

}  // namespace rs::app
