#include "rs/vehicle/param_service.hpp"

#include <cmath>
#include <cstring>

#include <fmt/format.h>

namespace rs::vehicle {

ParamService::ParamService(comms::ICommsPipeline& pipe, IScheduler& sched, const VehicleConfig& vc,
                           const CommandPolicy& pol, uint8_t gcs_sysid, uint8_t gcs_compid,
                           std::shared_ptr<ILogger> log, IEventSink& events)
    : pipe_(pipe), sched_(sched), vc_(vc), pol_(pol), gcs_sysid_(gcs_sysid), gcs_compid_(gcs_compid),
      log_(log->child({{"module", "param"}, {"vehicle", vc.callsign}})), events_(events) {
  sub_ = pipe_.subscribe({.sysid = vc_.id.sysid, .msgids = {MAVLINK_MSG_ID_PARAM_VALUE}},
                         [this](const comms::InboundMessage& in) { on_param(in); });
}

ParamService::~ParamService() {
  *alive_ = false;
  for (auto& [n, op] : pending_) {
    if (op.timer) sched_.cancel(op.timer);
  }
}

void ParamService::get(std::string name, ParamCallback cb) {
  if (name.empty() || name.size() > 16) {
    cb(fail(make_error(ErrorCode::kInvalidArgument, "parameter names are 1-16 characters").with("name", name)));
    return;
  }
  auto it = pending_.find(name);
  if (it != pending_.end()) {
    if (!it->second.set_value) {
      it->second.cbs.push_back(std::move(cb));  // coalesce concurrent reads
      return;
    }
    cb(fail(make_error(ErrorCode::kConflict, "a set of this parameter is in progress").with("name", name)));
    return;
  }
  Op& op = pending_[name];
  op.name = name;
  op.cbs.push_back(std::move(cb));
  send(op);
}

void ParamService::set(std::string name, float value, ParamCallback cb, std::string actor) {
  if (name.empty() || name.size() > 16) {
    cb(fail(make_error(ErrorCode::kInvalidArgument, "parameter names are 1-16 characters").with("name", name)));
    return;
  }
  if (!std::isfinite(value)) {
    cb(fail(make_error(ErrorCode::kInvalidArgument, "parameter value must be finite").with("name", name)));
    return;
  }
  if (pending_.contains(name)) {
    cb(fail(make_error(ErrorCode::kConflict, "an operation on this parameter is in progress").with("name", name)));
    return;
  }
  Op& op = pending_[name];
  op.name = name;
  op.set_value = value;
  op.actor = std::move(actor);
  op.cbs.push_back(std::move(cb));
  send(op);
}

void ParamService::send(Op& op) {
  ++op.attempts;
  mavlink_message_t m;
  char id[16] = {};
  std::memcpy(id, op.name.data(), op.name.size());
  if (op.set_value) {
    mavlink_msg_param_set_pack(gcs_sysid_, gcs_compid_, &m, vc_.id.sysid, 1, id, *op.set_value, MAV_PARAM_TYPE_REAL32);
  } else {
    mavlink_msg_param_request_read_pack(gcs_sysid_, gcs_compid_, &m, vc_.id.sysid, 1, id, -1);
  }
  auto r = pipe_.send({vc_.id.sysid}, m, {.cls = comms::MessageClass::kConfig});
  if (!r && r.error().code != ErrorCode::kNoRoute) {
    log_->warn("parameter request not sent; will retry", {{"name", op.name}, {"error", r.error().describe()}});
  }
  if (!r && r.error().code == ErrorCode::kNoRoute) {
    const std::string n = op.name;
    complete(n, fail(make_error(ErrorCode::kNoRoute, "parameter traffic needs the IP link").with("name", n).caused_by(r.error())));
    return;
  }
  const auto timeout = std::max<Duration>(std::chrono::milliseconds(pol_.ack_timeout_ms),
                                          3 * pipe_.expected_rtt({vc_.id.sysid}, comms::MessageClass::kConfig));
  std::weak_ptr<bool> alive = alive_;
  const std::string n = op.name;
  op.timer = sched_.schedule_after(timeout, [this, alive, n] {
    if (!alive.expired()) on_timeout(n);
  });
}

void ParamService::on_timeout(const std::string& name) {
  auto it = pending_.find(name);
  if (it == pending_.end()) return;
  it->second.timer = 0;
  if (it->second.attempts <= pol_.max_retries) {
    log_->debug("no PARAM_VALUE; retrying", {{"name", name}, {"attempt", std::to_string(it->second.attempts)}});
    send(it->second);
    return;
  }
  // ArduPilot does not answer reads of names it doesn't know (e.g. renamed between versions).
  complete(name, fail(make_error(ErrorCode::kTimeout, "no PARAM_VALUE from vehicle (unknown parameter name?)")
                          .with("name", name)
                          .with("attempts", std::to_string(it->second.attempts))));
}

void ParamService::on_param(const comms::InboundMessage& in) {
  mavlink_param_value_t pv;
  mavlink_msg_param_value_decode(&in.msg, &pv);
  const std::string name(pv.param_id, strnlen(pv.param_id, sizeof(pv.param_id)));
  auto it = pending_.find(name);
  if (it == pending_.end()) return;
  Op& op = it->second;
  if (op.set_value) {
    const float want = *op.set_value;
    if (std::fabs(pv.param_value - want) > 1e-4f * std::max(1.f, std::fabs(want))) {
      // ArduPilot echoes the old value if the set was refused (read-only, out of range).
      if (op.timer) sched_.cancel(op.timer);
      op.timer = 0;
      complete(name, fail(make_error(ErrorCode::kDenied, "vehicle did not accept the parameter value")
                              .with("name", name)
                              .with("requested", fmt::format("{}", want))
                              .with("actual", fmt::format("{}", pv.param_value))));
      return;
    }
    auto e = make_event("ParamSet", Severity::kInfo, fmt::format("{} {} = {}", vc_.callsign, name, pv.param_value));
    e.vehicle = vc_.callsign;
    e.actor = op.actor;
    e.details = {{"name", name}, {"value", pv.param_value}};
    events_.publish(std::move(e));
  }
  if (op.timer) sched_.cancel(op.timer);
  op.timer = 0;
  complete(name, pv.param_value);
}

void ParamService::complete(const std::string& name, Result<float> r) {
  auto it = pending_.find(name);
  if (it == pending_.end()) return;
  auto cbs = std::move(it->second.cbs);
  if (it->second.timer) sched_.cancel(it->second.timer);
  pending_.erase(it);
  if (!r) log_->warn("parameter operation failed", {{"name", name}, {"error", r.error().describe()}});
  for (auto& cb : cbs) cb(r);
}

}  // namespace rs::vehicle
