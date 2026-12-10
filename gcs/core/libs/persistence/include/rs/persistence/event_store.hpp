#pragma once
// EventStore (doc 03 M14): durable record of every domain event plus an audit table of operator actions.
// SQLite in WAL mode; writes happen on a dedicated writer thread (batched), so publishing never blocks the
// executor on disk I/O. If the disk fails the GCS keeps flying: errors are logged and counted, not thrown.

#include <condition_variable>
#include <deque>
#include <filesystem>
#include <memory>
#include <mutex>
#include <atomic>
#include <thread>

#include "rs/common/error.hpp"
#include "rs/common/events.hpp"
#include "rs/common/types.hpp"

struct sqlite3;

namespace rs::persistence {

struct AuditRecord {
  int64_t ts_unix_ms{0};
  std::string actor;
  std::string action;      // e.g. "VehicleService.Takeoff"
  std::string target;      // vehicle / "all"
  std::string params_json;
  std::string correlation_id;
  bool accepted{false};
  std::string error;
};

class EventStore {
 public:
  static Result<std::unique_ptr<EventStore>> open(const std::filesystem::path& db, std::shared_ptr<ILogger> log);
  ~EventStore();
  EventStore(const EventStore&) = delete;
  EventStore& operator=(const EventStore&) = delete;

  // Thread-safe, non-blocking: enqueue for the writer thread.
  void append(const Event& e);
  void audit(AuditRecord r);
  // Blocks until everything queued so far is on disk (tests, shutdown).
  void flush();
  void close();

  // Queries (any thread; separate read connection).
  Result<std::vector<Event>> query_events(uint64_t after_seq, size_t limit, std::string_view type = {}) const;
  Result<std::vector<AuditRecord>> query_audit(size_t limit) const;
  uint64_t write_errors() const { return write_errors_.load(); }

  // Subscribes to a bus: every published event is appended.
  void attach(EventBus& bus);

 private:
  EventStore(sqlite3* w, sqlite3* r, std::shared_ptr<ILogger> log);
  void run();

  sqlite3* wdb_;
  sqlite3* rdb_;
  std::shared_ptr<ILogger> log_;
  mutable std::mutex mu_;
  mutable std::mutex rmu_;
  std::condition_variable cv_;
  std::condition_variable flushed_cv_;
  std::deque<Event> events_;
  std::deque<AuditRecord> audits_;
  uint64_t enqueued_{0}, written_{0};
  bool stop_{false};
  std::atomic<uint64_t> write_errors_{0};
  std::thread writer_;
  EventBus* bus_{nullptr};
  uint64_t listener_{0};
};

}  // namespace rs::persistence
