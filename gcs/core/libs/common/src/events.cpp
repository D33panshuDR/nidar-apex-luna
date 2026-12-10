#include "rs/common/events.hpp"

namespace rs {

std::string_view to_string(Severity s) {
  switch (s) {
    case Severity::kDebug: return "debug";
    case Severity::kInfo: return "info";
    case Severity::kWarn: return "warn";
    case Severity::kError: return "error";
    case Severity::kCritical: return "critical";
  }
  return "info";
}

Event make_event(std::string type, Severity severity, std::string message) {
  Event e;
  e.type = std::move(type);
  e.severity = severity;
  e.message = std::move(message);
  return e;
}

EventBus::EventBus(std::shared_ptr<ILogger> log, size_t capacity)
    : log_(log->child({{"module", "events"}})), capacity_(capacity) {}

namespace {
Level level_for(Severity s) {
  switch (s) {
    case Severity::kDebug: return Level::kDebug;
    case Severity::kInfo: return Level::kInfo;
    case Severity::kWarn: return Level::kWarn;
    case Severity::kError: return Level::kError;
    case Severity::kCritical: return Level::kCritical;
  }
  return Level::kInfo;
}
}  // namespace

void EventBus::publish(Event e) {
  std::vector<Listener> listeners;
  {
    std::lock_guard lk(mu_);
    e.seq = next_seq_++;
    e.ts_unix_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                       std::chrono::system_clock::now().time_since_epoch())
                       .count();
    ring_.push_back(e);
    while (ring_.size() > capacity_) ring_.pop_front();
    for (const auto& [id, l] : listeners_) listeners.push_back(l);
  }
  cv_.notify_all();

  Fields f{{"event", e.type}, {"seq", std::to_string(e.seq)}};
  if (!e.vehicle.empty()) f.emplace_back("vehicle", e.vehicle);
  if (!e.command_id.empty()) f.emplace_back("command_id", e.command_id);
  if (!e.correlation_id.empty()) f.emplace_back("correlation_id", e.correlation_id);
  if (!e.actor.empty()) f.emplace_back("actor", e.actor);
  if (!e.details.empty()) f.emplace_back("details", e.details.dump());
  log_->log(level_for(e.severity), e.message.empty() ? e.type : e.message, f);

  for (auto& l : listeners) l(e);
}

uint64_t EventBus::add_listener(Listener l) {
  std::lock_guard lk(mu_);
  const uint64_t id = next_listener_++;
  listeners_.emplace(id, std::move(l));
  return id;
}

void EventBus::remove_listener(uint64_t id) {
  std::lock_guard lk(mu_);
  listeners_.erase(id);
}

std::vector<Event> EventBus::last(size_t n) const {
  std::lock_guard lk(mu_);
  const size_t k = std::min(n, ring_.size());
  return {ring_.end() - static_cast<std::ptrdiff_t>(k), ring_.end()};
}

std::vector<Event> EventBus::since(uint64_t after_seq, size_t max) const {
  std::lock_guard lk(mu_);
  std::vector<Event> out;
  for (const auto& e : ring_) {
    if (e.seq > after_seq) {
      out.push_back(e);
      if (out.size() >= max) break;
    }
  }
  return out;
}

bool EventBus::wait_after(uint64_t after_seq, std::chrono::milliseconds timeout) const {
  std::unique_lock lk(mu_);
  return cv_.wait_for(lk, timeout, [&] { return closed_ || next_seq_ - 1 > after_seq; }) && !closed_;
}

uint64_t EventBus::last_seq() const {
  std::lock_guard lk(mu_);
  return next_seq_ - 1;
}

void EventBus::close() {
  {
    std::lock_guard lk(mu_);
    closed_ = true;
  }
  cv_.notify_all();
}

bool EventBus::closed() const {
  std::lock_guard lk(mu_);
  return closed_;
}

}  // namespace rs
