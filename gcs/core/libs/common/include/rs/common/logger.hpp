#pragma once
// Logging port (doc 02 §6). Domain/application code depends only on ILogger; SpdlogLogger is the adapter.
// Mandatory fields (ts_utc, ts_mono, level, proc, module, msg) are added by the adapter; callers add
// vehicle / command_id / correlation_id etc. as Fields or bind them with child().

#include <atomic>
#include <filesystem>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace rs {

enum class Level : int { kTrace = 0, kDebug, kInfo, kWarn, kError, kCritical, kOff };
std::string_view to_string(Level level);
std::optional<Level> parse_level(std::string_view s);

using Fields = std::vector<std::pair<std::string, std::string>>;

class ILogger {
 public:
  virtual ~ILogger() = default;
  virtual void log(Level level, std::string_view msg, const Fields& fields = {}) = 0;
  // A logger with extra fields bound to every line, e.g. child({{"module","comms"},{"vehicle","D1"}}).
  virtual std::shared_ptr<ILogger> child(Fields bound) = 0;
  virtual bool enabled(Level level) const = 0;

  void trace(std::string_view m, const Fields& f = {}) { log(Level::kTrace, m, f); }
  void debug(std::string_view m, const Fields& f = {}) { log(Level::kDebug, m, f); }
  void info(std::string_view m, const Fields& f = {}) { log(Level::kInfo, m, f); }
  void warn(std::string_view m, const Fields& f = {}) { log(Level::kWarn, m, f); }
  void error(std::string_view m, const Fields& f = {}) { log(Level::kError, m, f); }
  void critical(std::string_view m, const Fields& f = {}) { log(Level::kCritical, m, f); }
};

// Runtime-adjustable per-module levels (DevService.SetLogLevel). Thread-safe.
class LogLevels {
 public:
  explicit LogLevels(Level default_level = Level::kInfo) : default_(default_level) {}
  void set(std::string_view module, Level level);  // module "" = default
  Level get(std::string_view module) const;

 private:
  mutable std::mutex mu_;
  Level default_;
  std::map<std::string, Level, std::less<>> per_module_;
};

struct LogSinkConfig {
  std::string proc = "rs_core";
  std::optional<std::filesystem::path> json_file;  // JSON lines, e.g. <run>/core.jsonl
  bool console = true;
  double repeat_window_s = 5.0;                    // collapse identical WARN+ lines inside this window
};

// Creates the root logger (module "core"). All children share sinks and levels.
std::shared_ptr<ILogger> make_spdlog_logger(const LogSinkConfig& cfg, std::shared_ptr<LogLevels> levels);
// Flushes all sinks (call before exit and from the crash handler).
void flush_logs();

class NullLogger final : public ILogger {
 public:
  void log(Level, std::string_view, const Fields&) override {}
  std::shared_ptr<ILogger> child(Fields) override { return std::make_shared<NullLogger>(); }
  bool enabled(Level) const override { return false; }
};

// Test helper: records lines (shared between parent and children).
class CapturingLogger final : public ILogger {
 public:
  struct Line {
    Level level;
    std::string msg;
    Fields fields;
  };
  CapturingLogger() : lines_(std::make_shared<Store>()) {}
  void log(Level level, std::string_view msg, const Fields& fields) override;
  std::shared_ptr<ILogger> child(Fields bound) override;
  bool enabled(Level) const override { return true; }
  std::vector<Line> lines() const;
  size_t count(Level level) const;
  bool contains(std::string_view substring) const;

 private:
  struct Store {
    mutable std::mutex mu;
    std::vector<Line> lines;
  };
  CapturingLogger(std::shared_ptr<Store> store, Fields bound) : lines_(std::move(store)), bound_(std::move(bound)) {}
  std::shared_ptr<Store> lines_;
  Fields bound_;
};

}  // namespace rs
