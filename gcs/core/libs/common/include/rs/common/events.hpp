#pragma once
// Domain events (doc 02 §6): typed facts streamed to the UI, persisted, used for replay. Every event is
// also logged at a level matching its severity.

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "rs/common/logger.hpp"

namespace rs {

enum class Severity : int { kDebug = 0, kInfo = 1, kWarn = 2, kError = 3, kCritical = 4 };
std::string_view to_string(Severity s);

struct Event {
  uint64_t seq{0};          // assigned by the bus
  int64_t ts_unix_ms{0};    // assigned by the bus
  std::string type;
  Severity severity{Severity::kInfo};
  std::string vehicle;
  std::string correlation_id;
  std::string command_id;
  std::string actor;
  std::string message;
  nlohmann::json details = nlohmann::json::object();
};

Event make_event(std::string type, Severity severity, std::string message);

// Port: anything that can publish events.
class IEventSink {
 public:
  virtual ~IEventSink() = default;
  virtual void publish(Event e) = 0;
};

// Thread-safe in-memory bus with a ring buffer for replay and blocking waits for streaming RPCs.
class EventBus final : public IEventSink {
 public:
  using Listener = std::function<void(const Event&)>;
  explicit EventBus(std::shared_ptr<ILogger> log, size_t capacity = 2000);

  void publish(Event e) override;
  uint64_t add_listener(Listener l);  // called synchronously in the publishing thread; must be cheap
  void remove_listener(uint64_t id);

  std::vector<Event> last(size_t n) const;
  std::vector<Event> since(uint64_t after_seq, size_t max = 1000) const;
  // Blocks until an event with seq > after_seq exists or timeout; returns true if one exists.
  bool wait_after(uint64_t after_seq, std::chrono::milliseconds timeout) const;
  uint64_t last_seq() const;
  // Wakes every waiter (used on shutdown).
  void close();
  bool closed() const;

 private:
  std::shared_ptr<ILogger> log_;
  size_t capacity_;
  mutable std::mutex mu_;
  mutable std::condition_variable cv_;
  std::deque<Event> ring_;
  uint64_t next_seq_{1};
  bool closed_{false};
  std::map<uint64_t, Listener> listeners_;
  uint64_t next_listener_{1};
};

}  // namespace rs
