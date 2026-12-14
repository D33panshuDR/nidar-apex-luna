#include "rs/vehicle/param_service.hpp"

#include <cmath>
#include <cstring>

#include <fmt/format.h>

namespace rs::vehicle {

namespace {
// Gaps re-requested per round. ArduPilot drops requests beyond its queue (20 in GCS_Param.cpp), so stay below.
constexpr size_t kGapBatch = 16;
// ArduPilot's index for a value that is not part of a list (the echo of a set, a read by name).
constexpr uint16_t kNoIndex = 0xffff;
}  // namespace

bool param_equal(float a, float b) { return std::fabs(a - b) <= 1e-5f * std::max(std::fabs(a), std::fabs(b)); }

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
  if (list_ && list_->timer) sched_.cancel(list_->timer);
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
  if (name.empty()) return;
  std::optional<float> old;
  if (const auto known = table_.values.find(name); known != table_.values.end()) old = known->second;
  if (table_.state != ParamTable::State::kNone) table_.values[name] = pv.param_value;
  if (list_) on_list_item(pv);
  auto it = pending_.find(name);
  if (it == pending_.end()) return;
  Op& op = it->second;
  if (op.set_value) {
    const float want = *op.set_value;
    if (!param_equal(pv.param_value, want)) {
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
    if (old) {
      e.details["old_value"] = *old;
      e.message += fmt::format(" (was {})", *old);
    }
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

void ParamService::fetch_all(std::function<void(Status)> cb) {
  if (list_) {
    cb(fail(make_error(ErrorCode::kConflict, "the parameters are already being read").with("vehicle", vc_.callsign)));
    return;
  }
  mavlink_message_t m;
  mavlink_msg_param_request_list_pack(gcs_sysid_, gcs_compid_, &m, vc_.id.sysid, 1);
  if (auto r = pipe_.send({vc_.id.sysid}, m, {.cls = comms::MessageClass::kConfig}); !r) {
    cb(fail(make_error(r.error().code, "cannot ask for the parameters").with("vehicle", vc_.callsign).caused_by(r.error())));
    return;
  }
  // The old values stay visible while the new ones arrive.
  table_.state = ParamTable::State::kLoading;
  table_.expected = table_.received = 0;
  table_.error.clear();
  list_.emplace();
  list_->cb = std::move(cb);
  arm_list_timer();
}

void ParamService::on_list_item(const mavlink_param_value_t& pv) {
  if (pv.param_index == kNoIndex || pv.param_index >= pv.param_count) return;
  table_.expected = pv.param_count;
  if (!list_->seen.insert(pv.param_index).second) return;
  table_.received = list_->seen.size();
  if (table_.received >= table_.expected) {
    finish_list(ok());
  } else {
    arm_list_timer();
  }
}

void ParamService::arm_list_timer() {
  if (list_->timer) sched_.cancel(list_->timer);
  const auto idle = std::max<Duration>(std::chrono::milliseconds(pol_.ack_timeout_ms),
                                       3 * pipe_.expected_rtt({vc_.id.sysid}, comms::MessageClass::kConfig));
  std::weak_ptr<bool> alive = alive_;
  list_->timer = sched_.schedule_after(idle, [this, alive] {
    if (!alive.expired()) on_list_idle();
  });
}

void ParamService::on_list_idle() {
  if (!list_) return;
  list_->timer = 0;
  list_->silent_rounds = list_->seen.size() > list_->seen_at_idle ? 0 : list_->silent_rounds + 1;
  list_->seen_at_idle = list_->seen.size();
  if (list_->silent_rounds > pol_.max_retries) {
    if (list_->seen.empty()) {
      finish_list(fail(make_error(ErrorCode::kTimeout, "the vehicle sent no parameters").with("vehicle", vc_.callsign)));
    } else {
      log_->warn("parameter list incomplete", {{"received", std::to_string(table_.received)}, {"expected", std::to_string(table_.expected)}});
      finish_list(ok());
    }
    return;
  }
  mavlink_message_t m;
  const auto send_one = [&] {
    if (auto r = pipe_.send({vc_.id.sysid}, m, {.cls = comms::MessageClass::kConfig}); !r) {
      log_->debug("parameter request not sent; will retry", {{"error", r.error().describe()}});
    }
  };
  if (list_->seen.empty()) {
    mavlink_msg_param_request_list_pack(gcs_sysid_, gcs_compid_, &m, vc_.id.sysid, 1);
    send_one();
  } else {
    const char by_index[16] = {};
    size_t asked = 0;
    for (size_t i = 0; i < table_.expected && asked < kGapBatch; ++i) {
      if (list_->seen.contains(static_cast<uint16_t>(i))) continue;
      mavlink_msg_param_request_read_pack(gcs_sysid_, gcs_compid_, &m, vc_.id.sysid, 1, by_index, static_cast<int16_t>(i));
      send_one();
      ++asked;
      if (!list_) return;  // an answer delivered inside send() completed the list
    }
  }
  arm_list_timer();
}

void ParamService::finish_list(Status st) {
  auto op = std::move(*list_);
  list_.reset();
  if (op.timer) sched_.cancel(op.timer);
  table_.state = table_.values.empty() ? ParamTable::State::kNone : ParamTable::State::kReady;
  if (st) {
    table_.read_at = sched_.now();
  } else {
    table_.error = st.error().message;
    log_->warn("parameter list failed", {{"error", st.error().describe()}});
  }
  op.cb(std::move(st));
}

}  // namespace rs::vehicle
