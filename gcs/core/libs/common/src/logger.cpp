#include "rs/common/logger.hpp"

#include <chrono>
#include <unordered_map>

#include <fmt/chrono.h>
#include <fmt/format.h>
#include <nlohmann/json.hpp>
#include <spdlog/async.h>
#include <spdlog/sinks/basic_file_sink.h>
#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/spdlog.h>

namespace rs {

std::string_view to_string(Level level) {
  switch (level) {
    case Level::kTrace: return "trace";
    case Level::kDebug: return "debug";
    case Level::kInfo: return "info";
    case Level::kWarn: return "warn";
    case Level::kError: return "error";
    case Level::kCritical: return "critical";
    case Level::kOff: return "off";
  }
  return "info";
}

std::optional<Level> parse_level(std::string_view s) {
  for (int i = 0; i <= static_cast<int>(Level::kOff); ++i) {
    auto l = static_cast<Level>(i);
    if (to_string(l) == s) return l;
  }
  if (s == "warning") return Level::kWarn;
  return std::nullopt;
}

void LogLevels::set(std::string_view module, Level level) {
  std::lock_guard lk(mu_);
  if (module.empty()) {
    default_ = level;
  } else {
    per_module_[std::string(module)] = level;
  }
}

Level LogLevels::get(std::string_view module) const {
  std::lock_guard lk(mu_);
  auto it = per_module_.find(module);
  return it == per_module_.end() ? default_ : it->second;
}

namespace {

spdlog::level::level_enum to_spd(Level l) {
  switch (l) {
    case Level::kTrace: return spdlog::level::trace;
    case Level::kDebug: return spdlog::level::debug;
    case Level::kInfo: return spdlog::level::info;
    case Level::kWarn: return spdlog::level::warn;
    case Level::kError: return spdlog::level::err;
    case Level::kCritical: return spdlog::level::critical;
    case Level::kOff: return spdlog::level::off;
  }
  return spdlog::level::info;
}

// Shared by a root logger and all its children.
struct Core {
  LogSinkConfig cfg;
  std::shared_ptr<LogLevels> levels;
  std::shared_ptr<spdlog::logger> console;
  std::shared_ptr<spdlog::logger> file;
  // Repeat suppression for WARN and above: key -> (window start, suppressed count).
  std::mutex rl_mu;
  std::unordered_map<std::string, std::pair<std::chrono::steady_clock::time_point, int>> recent;
};

std::mutex g_registry_mu;
std::vector<std::weak_ptr<Core>> g_cores;

class SpdlogLogger final : public ILogger {
 public:
  SpdlogLogger(std::shared_ptr<Core> core, Fields bound) : core_(std::move(core)), bound_(std::move(bound)) {
    for (const auto& [k, v] : bound_) {
      if (k == "module") module_ = v;
    }
  }

  bool enabled(Level level) const override { return level >= core_->levels->get(module_); }

  std::shared_ptr<ILogger> child(Fields bound) override {
    Fields merged = bound_;
    for (auto& kv : bound) {
      bool replaced = false;
      for (auto& existing : merged) {
        if (existing.first == kv.first) {
          existing.second = kv.second;
          replaced = true;
        }
      }
      if (!replaced) merged.push_back(std::move(kv));
    }
    return std::make_shared<SpdlogLogger>(core_, std::move(merged));
  }

  void log(Level level, std::string_view msg, const Fields& fields) override {
    if (!enabled(level)) return;
    int repeats = 0;
    if (level >= Level::kWarn && !suppress(msg, repeats)) return;

    const auto utc = std::chrono::system_clock::now();
    const auto mono = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    if (core_->file) {
      nlohmann::json j;
      j["ts_utc"] = fmt::format("{:%Y-%m-%dT%H:%M:%S}Z", std::chrono::floor<std::chrono::milliseconds>(utc));
      j["ts_mono"] = mono;
      j["level"] = to_string(level);
      j["proc"] = core_->cfg.proc;
      j["module"] = module_;
      j["msg"] = msg;
      for (const auto& [k, v] : bound_) {
        if (k != "module") j[k] = v;
      }
      for (const auto& [k, v] : fields) j[k] = v;
      if (repeats > 0) j["repeated"] = repeats;
      core_->file->log(to_spd(level), "{}", j.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace));
    }
    if (core_->console) {
      std::string extra;
      for (const auto& [k, v] : bound_) {
        if (k != "module") extra += fmt::format(" {}={}", k, v);
      }
      for (const auto& [k, v] : fields) extra += fmt::format(" {}={}", k, v);
      if (repeats > 0) extra += fmt::format(" (repeated {}x)", repeats);
      core_->console->log(to_spd(level), "[{}] {}{}", module_, msg, extra);
    }
  }

 private:
  // Returns false if the line must be dropped; `repeats` = lines suppressed since the last one shown.
  bool suppress(std::string_view msg, int& repeats) {
    const auto now = std::chrono::steady_clock::now();
    const std::string key = module_ + "|" + std::string(msg);
    std::lock_guard lk(core_->rl_mu);
    auto& [start, count] = core_->recent[key];
    const auto window = std::chrono::duration<double>(core_->cfg.repeat_window_s);
    if (start.time_since_epoch().count() != 0 && now - start < window) {
      ++count;
      return false;
    }
    repeats = count;
    start = now;
    count = 0;
    if (core_->recent.size() > 4096) core_->recent.clear();
    return true;
  }

  std::shared_ptr<Core> core_;
  Fields bound_;
  std::string module_ = "core";
};

}  // namespace

std::shared_ptr<ILogger> make_spdlog_logger(const LogSinkConfig& cfg, std::shared_ptr<LogLevels> levels) {
  static std::once_flag pool_once;
  std::call_once(pool_once, [] { spdlog::init_thread_pool(16384, 1); });

  auto core = std::make_shared<Core>();
  core->cfg = cfg;
  core->levels = std::move(levels);
  if (cfg.console) {
    auto sink = std::make_shared<spdlog::sinks::stderr_color_sink_mt>();
    core->console = std::make_shared<spdlog::async_logger>(cfg.proc + "-console", sink, spdlog::thread_pool(),
                                                           spdlog::async_overflow_policy::overrun_oldest);
    core->console->set_pattern("%H:%M:%S.%e %^%-5l%$ %v");
    core->console->set_level(spdlog::level::trace);
  }
  if (cfg.json_file) {
    std::filesystem::create_directories(cfg.json_file->parent_path());
    auto sink = std::make_shared<spdlog::sinks::basic_file_sink_mt>(cfg.json_file->string(), false);
    core->file = std::make_shared<spdlog::async_logger>(cfg.proc + "-json", sink, spdlog::thread_pool(),
                                                        spdlog::async_overflow_policy::overrun_oldest);
    core->file->set_pattern("%v");
    core->file->set_level(spdlog::level::trace);
    core->file->flush_on(spdlog::level::warn);
  }
  {
    std::lock_guard lk(g_registry_mu);
    g_cores.push_back(core);
  }
  return std::make_shared<SpdlogLogger>(core, Fields{{"module", "core"}});
}

void flush_logs() {
  std::lock_guard lk(g_registry_mu);
  for (auto& w : g_cores) {
    if (auto c = w.lock()) {
      if (c->console) c->console->flush();
      if (c->file) c->file->flush();
    }
  }
}

// ---------------------------------------------------------------- CapturingLogger
void CapturingLogger::log(Level level, std::string_view msg, const Fields& fields) {
  Fields all = bound_;
  all.insert(all.end(), fields.begin(), fields.end());
  std::lock_guard lk(lines_->mu);
  lines_->lines.push_back({level, std::string(msg), std::move(all)});
}

std::shared_ptr<ILogger> CapturingLogger::child(Fields bound) {
  Fields merged = bound_;
  merged.insert(merged.end(), bound.begin(), bound.end());
  return std::shared_ptr<CapturingLogger>(new CapturingLogger(lines_, std::move(merged)));
}

std::vector<CapturingLogger::Line> CapturingLogger::lines() const {
  std::lock_guard lk(lines_->mu);
  return lines_->lines;
}

size_t CapturingLogger::count(Level level) const {
  std::lock_guard lk(lines_->mu);
  size_t n = 0;
  for (const auto& l : lines_->lines) n += l.level == level ? 1 : 0;
  return n;
}

bool CapturingLogger::contains(std::string_view substring) const {
  std::lock_guard lk(lines_->mu);
  for (const auto& l : lines_->lines) {
    if (l.msg.find(substring) != std::string::npos) return true;
  }
  return false;
}

}  // namespace rs
