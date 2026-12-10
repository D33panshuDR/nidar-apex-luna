#include "rs/persistence/event_store.hpp"

#include <sqlite3.h>

#include <fmt/format.h>

namespace rs::persistence {

namespace {

constexpr const char* kSchema = R"sql(
PRAGMA journal_mode=WAL;
PRAGMA synchronous=NORMAL;
CREATE TABLE IF NOT EXISTS events (
  seq INTEGER, ts_unix_ms INTEGER, type TEXT, severity INTEGER, vehicle TEXT, correlation_id TEXT,
  command_id TEXT, actor TEXT, message TEXT, details TEXT, run_id TEXT);
CREATE INDEX IF NOT EXISTS events_seq ON events(seq);
CREATE INDEX IF NOT EXISTS events_type ON events(type);
CREATE TABLE IF NOT EXISTS audit (
  ts_unix_ms INTEGER, actor TEXT, action TEXT, target TEXT, params TEXT, correlation_id TEXT,
  accepted INTEGER, error TEXT);
)sql";

Status exec(sqlite3* db, const char* sql) {
  char* err = nullptr;
  if (sqlite3_exec(db, sql, nullptr, nullptr, &err) != SQLITE_OK) {
    std::string m = err ? err : "unknown";
    sqlite3_free(err);
    return fail(make_error(ErrorCode::kInternal, "sqlite exec failed").with("error", m));
  }
  return ok();
}

struct Stmt {
  sqlite3_stmt* s{nullptr};
  ~Stmt() { sqlite3_finalize(s); }
};

void bind_text(sqlite3_stmt* s, int i, const std::string& v) {
  sqlite3_bind_text(s, i, v.c_str(), static_cast<int>(v.size()), SQLITE_TRANSIENT);
}
std::string col_text(sqlite3_stmt* s, int i) {
  const auto* p = sqlite3_column_text(s, i);
  return p ? std::string(reinterpret_cast<const char*>(p)) : std::string();
}

}  // namespace

Result<std::unique_ptr<EventStore>> EventStore::open(const std::filesystem::path& path, std::shared_ptr<ILogger> log) {
  std::error_code ec;
  if (path.has_parent_path()) std::filesystem::create_directories(path.parent_path(), ec);
  sqlite3* w = nullptr;
  if (sqlite3_open(path.c_str(), &w) != SQLITE_OK) {
    std::string m = w ? sqlite3_errmsg(w) : "out of memory";
    sqlite3_close(w);
    return fail(make_error(ErrorCode::kInternal, "cannot open event store").with("path", path.string()).with("error", m));
  }
  if (auto st = exec(w, kSchema); !st) {
    sqlite3_close(w);
    return fail(std::move(st.error()).with("path", path.string()));
  }
  sqlite3* r = nullptr;
  if (sqlite3_open_v2(path.c_str(), &r, SQLITE_OPEN_READONLY, nullptr) != SQLITE_OK) {
    sqlite3_close(r);
    sqlite3_close(w);
    return fail(make_error(ErrorCode::kInternal, "cannot open event store for reading").with("path", path.string()));
  }
  sqlite3_busy_timeout(r, 1000);
  return std::unique_ptr<EventStore>(new EventStore(w, r, std::move(log)));
}

EventStore::EventStore(sqlite3* w, sqlite3* r, std::shared_ptr<ILogger> log)
    : wdb_(w), rdb_(r), log_(log->child({{"module", "event_store"}})) {
  writer_ = std::thread([this] { run(); });
}

EventStore::~EventStore() { close(); }

void EventStore::attach(EventBus& bus) {
  bus_ = &bus;
  listener_ = bus.add_listener([this](const Event& e) { append(e); });
}

void EventStore::append(const Event& e) {
  {
    std::lock_guard lk(mu_);
    if (stop_) return;
    events_.push_back(e);
    ++enqueued_;
  }
  cv_.notify_one();
}

void EventStore::audit(AuditRecord r) {
  {
    std::lock_guard lk(mu_);
    if (stop_) return;
    audits_.push_back(std::move(r));
    ++enqueued_;
  }
  cv_.notify_one();
}

void EventStore::flush() {
  std::unique_lock lk(mu_);
  const uint64_t target = enqueued_;
  flushed_cv_.wait(lk, [&] { return written_ >= target || stop_; });
}

void EventStore::close() {
  if (bus_) {
    bus_->remove_listener(listener_);
    bus_ = nullptr;
  }
  {
    std::lock_guard lk(mu_);
    if (stop_ && !writer_.joinable()) return;
    stop_ = true;
  }
  cv_.notify_all();
  if (writer_.joinable()) writer_.join();
  if (wdb_) sqlite3_close(wdb_);
  if (rdb_) sqlite3_close(rdb_);
  wdb_ = nullptr;
  rdb_ = nullptr;
}

void EventStore::run() {
  Stmt ins_e, ins_a;
  sqlite3_prepare_v2(wdb_,
                     "INSERT INTO events(seq,ts_unix_ms,type,severity,vehicle,correlation_id,command_id,actor,message,details)"
                     " VALUES(?,?,?,?,?,?,?,?,?,?)", -1, &ins_e.s, nullptr);
  sqlite3_prepare_v2(wdb_,
                     "INSERT INTO audit(ts_unix_ms,actor,action,target,params,correlation_id,accepted,error)"
                     " VALUES(?,?,?,?,?,?,?,?)", -1, &ins_a.s, nullptr);
  for (;;) {
    std::deque<Event> evs;
    std::deque<AuditRecord> aus;
    {
      std::unique_lock lk(mu_);
      cv_.wait(lk, [&] { return stop_ || !events_.empty() || !audits_.empty(); });
      evs.swap(events_);
      aus.swap(audits_);
      if (stop_ && evs.empty() && aus.empty()) {
        flushed_cv_.notify_all();
        return;
      }
    }
    (void)exec(wdb_, "BEGIN");
    for (const auto& e : evs) {
      auto* s = ins_e.s;
      sqlite3_reset(s);
      sqlite3_bind_int64(s, 1, static_cast<sqlite3_int64>(e.seq));
      sqlite3_bind_int64(s, 2, e.ts_unix_ms);
      bind_text(s, 3, e.type);
      sqlite3_bind_int(s, 4, static_cast<int>(e.severity));
      bind_text(s, 5, e.vehicle);
      bind_text(s, 6, e.correlation_id);
      bind_text(s, 7, e.command_id);
      bind_text(s, 8, e.actor);
      bind_text(s, 9, e.message);
      bind_text(s, 10, e.details.dump());
      if (sqlite3_step(s) != SQLITE_DONE) ++write_errors_;
    }
    for (const auto& a : aus) {
      auto* s = ins_a.s;
      sqlite3_reset(s);
      sqlite3_bind_int64(s, 1, a.ts_unix_ms);
      bind_text(s, 2, a.actor);
      bind_text(s, 3, a.action);
      bind_text(s, 4, a.target);
      bind_text(s, 5, a.params_json);
      bind_text(s, 6, a.correlation_id);
      sqlite3_bind_int(s, 7, a.accepted ? 1 : 0);
      bind_text(s, 8, a.error);
      if (sqlite3_step(s) != SQLITE_DONE) ++write_errors_;
    }
    if (!exec(wdb_, "COMMIT")) {
      ++write_errors_;
      log_->error("event store commit failed", {{"error", sqlite3_errmsg(wdb_)}});
    }
    {
      std::lock_guard lk(mu_);
      written_ += evs.size() + aus.size();
    }
    flushed_cv_.notify_all();
  }
}

Result<std::vector<Event>> EventStore::query_events(uint64_t after_seq, size_t limit, std::string_view type) const {
  std::lock_guard lk(rmu_);
  if (!rdb_) return fail(ErrorCode::kServiceUnavailable, "event store closed");
  Stmt q;
  const char* sql = type.empty()
                        ? "SELECT seq,ts_unix_ms,type,severity,vehicle,correlation_id,command_id,actor,message,details FROM events WHERE seq>? ORDER BY rowid LIMIT ?"
                        : "SELECT seq,ts_unix_ms,type,severity,vehicle,correlation_id,command_id,actor,message,details FROM events WHERE seq>? AND type=? ORDER BY rowid LIMIT ?";
  if (sqlite3_prepare_v2(rdb_, sql, -1, &q.s, nullptr) != SQLITE_OK) {
    return fail(make_error(ErrorCode::kInternal, "query prepare failed").with("error", sqlite3_errmsg(rdb_)));
  }
  int i = 1;
  sqlite3_bind_int64(q.s, i++, static_cast<sqlite3_int64>(after_seq));
  if (!type.empty()) bind_text(q.s, i++, std::string(type));
  sqlite3_bind_int64(q.s, i, static_cast<sqlite3_int64>(limit));
  std::vector<Event> out;
  while (sqlite3_step(q.s) == SQLITE_ROW) {
    Event e;
    e.seq = static_cast<uint64_t>(sqlite3_column_int64(q.s, 0));
    e.ts_unix_ms = sqlite3_column_int64(q.s, 1);
    e.type = col_text(q.s, 2);
    e.severity = static_cast<Severity>(sqlite3_column_int(q.s, 3));
    e.vehicle = col_text(q.s, 4);
    e.correlation_id = col_text(q.s, 5);
    e.command_id = col_text(q.s, 6);
    e.actor = col_text(q.s, 7);
    e.message = col_text(q.s, 8);
    e.details = nlohmann::json::parse(col_text(q.s, 9), nullptr, false);
    out.push_back(std::move(e));
  }
  return out;
}

Result<std::vector<AuditRecord>> EventStore::query_audit(size_t limit) const {
  std::lock_guard lk(rmu_);
  if (!rdb_) return fail(ErrorCode::kServiceUnavailable, "event store closed");
  Stmt q;
  if (sqlite3_prepare_v2(rdb_, "SELECT ts_unix_ms,actor,action,target,params,correlation_id,accepted,error FROM audit ORDER BY rowid DESC LIMIT ?",
                         -1, &q.s, nullptr) != SQLITE_OK) {
    return fail(make_error(ErrorCode::kInternal, "query prepare failed").with("error", sqlite3_errmsg(rdb_)));
  }
  sqlite3_bind_int64(q.s, 1, static_cast<sqlite3_int64>(limit));
  std::vector<AuditRecord> out;
  while (sqlite3_step(q.s) == SQLITE_ROW) {
    out.push_back({sqlite3_column_int64(q.s, 0), col_text(q.s, 1), col_text(q.s, 2), col_text(q.s, 3), col_text(q.s, 4),
                   col_text(q.s, 5), sqlite3_column_int(q.s, 6) != 0, col_text(q.s, 7)});
  }
  return out;
}

}  // namespace rs::persistence
