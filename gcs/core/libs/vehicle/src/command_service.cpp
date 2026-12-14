#include "rs/vehicle/command_service.hpp"

#include <algorithm>

#include <fmt/format.h>

#include "rs/mavlink/util.hpp"

namespace rs::vehicle {

using namespace std::chrono_literals;

std::string_view to_string(Priority p) {
  switch (p) {
    case Priority::kDev: return "DEV";
    case Priority::kMission: return "MISSION";
    case Priority::kSafety: return "SAFETY";
  }
  return "?";
}

CommandService::CommandService(comms::ICommsPipeline& pipe, IScheduler& sched, const VehicleConfig& vc,
                               const CommandPolicy& pol, uint8_t gcs_sysid, uint8_t gcs_compid,
                               std::shared_ptr<ILogger> log, IEventSink& events)
    : pipe_(pipe), sched_(sched), vc_(vc), pol_(pol), gcs_sysid_(gcs_sysid), gcs_compid_(gcs_compid),
      log_(log->child({{"module", "command"}, {"vehicle", vc.callsign}})), events_(events) {
  ack_sub_ = pipe_.subscribe({.sysid = vc_.id.sysid, .msgids = {MAVLINK_MSG_ID_COMMAND_ACK}},
                             [this](const comms::InboundMessage& in) { on_ack(in); });
}

CommandService::~CommandService() {
  *alive_ = false;
  if (timer_) sched_.cancel(timer_);
}

comms::MessageClass CommandService::cls_for(Priority p) const {
  return p == Priority::kSafety ? comms::MessageClass::kSafetyCommand : comms::MessageClass::kTaskCommand;
}

Duration CommandService::ack_timeout() const {
  const auto rtt = pipe_.expected_rtt({vc_.id.sysid}, comms::MessageClass::kTaskCommand);
  return std::max<Duration>(std::chrono::milliseconds(pol_.ack_timeout_ms), 3 * rtt);
}

CommandId CommandService::submit(CommandRequest req, CommandCallback cb) {
  Pending p{CommandId{new_id("c")}, std::move(req), std::move(cb), sched_.now(), 0, std::nullopt, {}};
  const CommandId id = p.id;
  const std::string name = mav::command_name(p.req.command);

  auto ev = make_event("CommandSubmitted", Severity::kInfo, fmt::format("{} {} ({})", vc_.callsign, name, to_string(p.req.ctx.priority)));
  ev.vehicle = vc_.callsign;
  ev.command_id = id.value;
  ev.actor = p.req.ctx.actor;
  ev.correlation_id = p.req.ctx.correlation_id;
  ev.details = {{"command", name}, {"params", p.req.params}, {"priority", to_string(p.req.ctx.priority)}};
  events_.publish(std::move(ev));

  if (!pipe_.can_route({vc_.id.sysid}, cls_for(p.req.ctx.priority)) &&
      pipe_.link_state({vc_.id.sysid}) != comms::CompositeLinkState::kNoLink) {
    // A route exists in principle but not for this class right now (e.g. LoRa-only): fail fast.
    finish(std::move(p), fail(make_error(ErrorCode::kNoRoute, "command cannot be routed in current link state")
                                  .with("vehicle", vc_.callsign)
                                  .with("command", name)));
    return id;
  }

  if (p.req.ctx.priority == Priority::kSafety) {
    // Preemption: drop non-safety work so nothing stale runs after the safety action.
    std::deque<Pending> keep;
    std::deque<Pending> dropped;
    for (auto& q : queue_) (q.req.ctx.priority == Priority::kSafety ? keep : dropped).push_back(std::move(q));
    queue_ = std::move(keep);
    if (inflight_ && inflight_->req.ctx.priority != Priority::kSafety) {
      if (timer_) sched_.cancel(timer_);
      timer_ = 0;
      dropped.push_front(std::move(*inflight_));
      inflight_.reset();
    }
    for (auto& d : dropped) {
      finish(std::move(d), fail(make_error(ErrorCode::kCancelled, "preempted by safety command").with("by", name)));
    }
  }

  if (queue_.size() >= pol_.queue_limit) {
    finish(std::move(p), fail(make_error(ErrorCode::kQueueFull, "command queue full").with("vehicle", vc_.callsign)));
    return id;
  }
  // Insert after the last entry with priority >= ours (stable).
  auto it = std::find_if(queue_.begin(), queue_.end(),
                         [&](const Pending& q) { return q.req.ctx.priority < p.req.ctx.priority; });
  queue_.insert(it, std::move(p));
  pump();
  return id;
}

void CommandService::pump() {
  if (inflight_ || queue_.empty()) return;
  inflight_ = std::move(queue_.front());
  queue_.pop_front();
  transmit();
}

void CommandService::transmit() {
  Pending& p = *inflight_;
  ++p.attempts;
  mavlink_message_t m;
  const auto& a = p.req.params;
  if (const auto& at = p.req.location) {
    mavlink_msg_command_int_pack(gcs_sysid_, gcs_compid_, &m, vc_.id.sysid, p.req.target_compid, MAV_FRAME_GLOBAL, p.req.command, 0, 0, a[0],
                                 a[1], a[2], a[3], static_cast<int32_t>(std::lround(at->lat_deg * 1e7)),
                                 static_cast<int32_t>(std::lround(at->lon_deg * 1e7)), at->alt_amsl_m);
  } else {
    mavlink_msg_command_long_pack(gcs_sysid_, gcs_compid_, &m, vc_.id.sysid, p.req.target_compid, p.req.command,
                                  static_cast<uint8_t>(std::min(p.attempts - 1, 255)), a[0], a[1], a[2], a[3], a[4],
                                  a[5], a[6]);
  }
  comms::SendOptions o{.cls = cls_for(p.req.ctx.priority), .ttl = std::chrono::duration_cast<std::chrono::milliseconds>(ack_timeout()),
                       .reliable = false, .correlation_id = p.req.ctx.correlation_id};
  auto r = pipe_.send({vc_.id.sysid}, m, o);
  log_->debug("command sent", {{"command_id", p.id.value}, {"command", mav::command_name(p.req.command)},
                               {"attempt", std::to_string(p.attempts)}, {"ok", r ? "true" : "false"}});
  if (!r) {
    if (r.error().code == ErrorCode::kNoRoute) {
      Pending done = std::move(*inflight_);
      inflight_.reset();
      finish(std::move(done), fail(make_error(ErrorCode::kNoRoute, "command could not be routed").caused_by(r.error())));
      pump();
      return;
    }
    log_->warn("command send failed; will retry", {{"command_id", p.id.value}, {"error", r.error().describe()}});
  }
  std::weak_ptr<bool> alive = alive_;
  timer_ = sched_.schedule_after(ack_timeout(), [this, alive] {
    if (alive.expired()) return;
    timer_ = 0;
    on_timeout();
  });
}

void CommandService::retry_later(Duration delay) {
  std::weak_ptr<bool> alive = alive_;
  if (timer_) sched_.cancel(timer_);
  timer_ = sched_.schedule_after(delay, [this, alive] {
    if (alive.expired()) return;
    timer_ = 0;
    if (inflight_) transmit();
  });
}

void CommandService::on_timeout() {
  if (!inflight_) return;
  Pending& p = *inflight_;
  const TimePoint now = sched_.now();
  if (p.final_deadline != TimePoint{} ) {
    // IN_PROGRESS was reported: keep waiting for the final result until the overall deadline.
    if (now < p.final_deadline) {
      std::weak_ptr<bool> alive = alive_;
      timer_ = sched_.schedule_after(ack_timeout(), [this, alive] {
        if (alive.expired()) return;
        timer_ = 0;
        on_timeout();
      });
      return;
    }
  } else if (p.attempts <= pol_.max_retries) {
    log_->warn("no COMMAND_ACK; retrying", {{"command_id", p.id.value}, {"command", mav::command_name(p.req.command)},
                                           {"attempt", std::to_string(p.attempts)}});
    transmit();
    return;
  }
  Pending done = std::move(*inflight_);
  inflight_.reset();
  const int attempts = done.attempts;
  finish(std::move(done), fail(make_error(ErrorCode::kTimeout, "no COMMAND_ACK")
                                   .with("vehicle", vc_.callsign)
                                   .with("attempts", std::to_string(attempts))
                                   .with("link", std::string(comms::to_string(pipe_.link_state({vc_.id.sysid}))))));
  pump();
}

void CommandService::on_ack(const comms::InboundMessage& in) {
  mavlink_command_ack_t ack;
  mavlink_msg_command_ack_decode(&in.msg, &ack);
  if (!inflight_ || ack.command != inflight_->req.command) {
    log_->debug("unmatched COMMAND_ACK", {{"command", mav::command_name(ack.command)},
                                          {"result", std::string(mav::result_name(ack.result))}});
    return;
  }
  if (ack.target_system != 0 && ack.target_system != gcs_sysid_) return;  // ack for another GCS
  Pending& p = *inflight_;
  p.last_result = ack.result;
  switch (ack.result) {
    case MAV_RESULT_IN_PROGRESS:
      if (p.final_deadline == TimePoint{}) p.final_deadline = sched_.now() + 10 * ack_timeout();
      if (timer_) sched_.cancel(timer_);
      timer_ = 0;
      on_timeout();  // re-arms the wait
      return;
    case MAV_RESULT_TEMPORARILY_REJECTED:
      if (p.attempts <= pol_.max_retries) {
        log_->info("command temporarily rejected; backing off", {{"command_id", p.id.value}});
        retry_later(std::chrono::milliseconds(pol_.temp_rejected_backoff_ms));
        return;
      }
      break;
    default: break;
  }
  if (timer_) sched_.cancel(timer_);
  timer_ = 0;
  Pending done = std::move(*inflight_);
  inflight_.reset();
  const std::string rn(mav::result_name(ack.result));
  Status st = ok();
  switch (ack.result) {
    case MAV_RESULT_ACCEPTED: break;
    case MAV_RESULT_DENIED: st = fail(make_error(ErrorCode::kDenied, "vehicle denied the command").with("result", rn)); break;
    case MAV_RESULT_UNSUPPORTED: st = fail(make_error(ErrorCode::kNotImplemented, "vehicle does not support the command").with("result", rn)); break;
    case MAV_RESULT_TEMPORARILY_REJECTED: st = fail(make_error(ErrorCode::kDenied, "vehicle kept rejecting the command").with("result", rn)); break;
    default: st = fail(make_error(ErrorCode::kFailed, "command failed on the vehicle").with("result", rn)); break;
  }
  finish(std::move(done), std::move(st));
  pump();
}

void CommandService::finish(Pending p, Status st) {
  CommandOutcome out{p.id, p.req.command, std::move(st), p.last_result, p.attempts, sched_.now() - p.submitted};
  const std::string name = mav::command_name(p.req.command);
  const bool good = out.status.has_value();
  auto ev = make_event("CommandResult", good ? Severity::kInfo : Severity::kWarn,
                       good ? fmt::format("{} {} accepted", vc_.callsign, name)
                            : fmt::format("{} {} failed: {}", vc_.callsign, name, out.status.error().message));
  ev.vehicle = vc_.callsign;
  ev.command_id = p.id.value;
  ev.actor = p.req.ctx.actor;
  ev.correlation_id = p.req.ctx.correlation_id;
  ev.details = {{"command", name},
                {"ok", good},
                {"attempts", out.attempts},
                {"elapsed_ms", std::chrono::duration_cast<std::chrono::milliseconds>(out.elapsed).count()}};
  if (out.mav_result) ev.details["mav_result"] = mav::result_name(*out.mav_result);
  if (!good) {
    ev.details["error_code"] = to_string(out.status.error().code);
    ev.details["error"] = out.status.error().describe();
  }
  events_.publish(std::move(ev));
  if (good) {
    log_->info("command accepted", {{"command_id", p.id.value}, {"command", name}, {"attempts", std::to_string(out.attempts)}});
  } else {
    log_->warn("command failed", {{"command_id", p.id.value}, {"command", name}, {"error", out.status.error().describe()}});
  }
  if (p.cb) p.cb(out);
}

void CommandService::cancel_all(std::string_view reason) {
  if (timer_) sched_.cancel(timer_);
  timer_ = 0;
  std::deque<Pending> all;
  if (inflight_) all.push_back(std::move(*inflight_));
  inflight_.reset();
  for (auto& q : queue_) all.push_back(std::move(q));
  queue_.clear();
  for (auto& p : all) finish(std::move(p), fail(make_error(ErrorCode::kCancelled, std::string(reason))));
}

nlohmann::json CommandService::dump() const {
  nlohmann::json j;
  if (inflight_) {
    j["inflight"] = {{"id", inflight_->id.value}, {"command", mav::command_name(inflight_->req.command)},
                     {"attempts", inflight_->attempts}, {"priority", to_string(inflight_->req.ctx.priority)}};
  }
  j["queue"] = nlohmann::json::array();
  for (const auto& q : queue_) {
    j["queue"].push_back({{"id", q.id.value}, {"command", mav::command_name(q.req.command)},
                          {"priority", to_string(q.req.ctx.priority)}});
  }
  return j;
}

}  // namespace rs::vehicle
