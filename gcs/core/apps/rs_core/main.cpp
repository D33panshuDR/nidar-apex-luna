// rs_core: the RescueSwarm GCS core process. Composition happens in GcsApp; this file only handles the
// process concerns: CLI, run directory, logging setup, signals, crash reports.

#include <execinfo.h>
#include <fcntl.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstring>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <thread>

#include <CLI/CLI.hpp>
#include <fmt/chrono.h>
#include <fmt/format.h>
#include <nlohmann/json.hpp>

#include "rs/api/server.hpp"
#include "rs/app/gcs_app.hpp"

namespace {

std::atomic<bool> g_stop{false};
int g_crash_fd = -1;

void on_signal(int) { g_stop = true; }

void on_crash(int sig) {
  // Async-signal-safe only: write a raw backtrace to the crash file and stderr, then re-raise.
  void* frames[64];
  const int n = backtrace(frames, 64);
  const char* hdr = "\n*** rs_core crashed; backtrace:\n";
  if (g_crash_fd >= 0) {
    (void)!write(g_crash_fd, hdr, strlen(hdr));
    backtrace_symbols_fd(frames, n, g_crash_fd);
  }
  (void)!write(STDERR_FILENO, hdr, strlen(hdr));
  backtrace_symbols_fd(frames, n, STDERR_FILENO);
  rs::flush_logs();
  std::signal(sig, SIG_DFL);
  std::raise(sig);
}

}  // namespace

int main(int argc, char** argv) {
  CLI::App cli{"RescueSwarm GCS core"};
  std::string config_dir = "config";
  std::string profile = "sitl";
  std::string run_root = "runs";
  std::string listen;
  std::string log_level;
  std::string bind_host = "0.0.0.0";
  uint16_t discovery_port = 14550;
  bool no_tlog = false;
  bool check_config = false;
  cli.add_option("--config", config_dir, "configuration directory")->check(CLI::ExistingDirectory);
  cli.add_option("--profile", profile, "dev | sitl | competition");
  cli.add_option("--runs", run_root, "parent directory for run directories");
  cli.add_option("--listen", listen, "gRPC listen address (overrides profile)");
  cli.add_option("--log-level", log_level, "default log level (overrides profile)");
  cli.add_option("--bind", bind_host, "address for vehicle UDP sockets");
  cli.add_option("--discovery-port", discovery_port,
                 "UDP port where drones not in the fleet are listed for one-click add (0 = off)");
  cli.add_flag("--no-tlog", no_tlog, "do not write MAVLink tlogs");
  cli.add_flag("--check-config", check_config, "validate configuration and exit");
  CLI11_PARSE(cli, argc, argv);

  auto cfg = rs::load_config(config_dir, profile);
  if (!cfg) {
    std::cerr << "configuration invalid:\n  " << cfg.error().describe() << "\n";
    return 2;
  }
  if (check_config) {
    std::cout << "configuration OK: " << cfg->fleet.vehicles.size() << " vehicles, profile " << cfg->profile.name << "\n";
    return 0;
  }

  const auto now = std::chrono::system_clock::now();
  const auto run_dir = std::filesystem::path(run_root) / fmt::format("{:%Y%m%d-%H%M%S}-{}", now, cfg->profile.name);
  std::error_code ec;
  std::filesystem::create_directories(run_dir, ec);
  if (ec) {
    std::cerr << "cannot create run directory " << run_dir << ": " << ec.message() << "\n";
    return 2;
  }
  {
    std::error_code lec;
    const auto latest = std::filesystem::path(run_root) / "latest";
    std::filesystem::remove(latest, lec);
    std::filesystem::create_directory_symlink(run_dir.filename(), latest, lec);
  }

  const std::string lvl_str = log_level.empty() ? cfg->profile.log_level : log_level;
  auto lvl = rs::parse_level(lvl_str);
  if (!lvl) {
    std::cerr << "bad log level: " << lvl_str << "\n";
    return 2;
  }
  auto levels = std::make_shared<rs::LogLevels>(*lvl);
  rs::LogSinkConfig sink;
  sink.json_file = run_dir / "core.jsonl";
  auto log = rs::make_spdlog_logger(sink, levels);

  const auto crash_path = run_dir / "crash.txt";
  g_crash_fd = ::open(crash_path.c_str(), O_WRONLY | O_CREAT | O_APPEND, 0644);
  for (int s : {SIGSEGV, SIGABRT, SIGFPE, SIGILL, SIGBUS}) std::signal(s, on_crash);
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);
  std::signal(SIGPIPE, SIG_IGN);

  {
    std::ofstream meta(run_dir / "run.json");
    meta << nlohmann::json{{"pid", ::getpid()},
                           {"profile", cfg->profile.name},
                           {"config_dir", std::filesystem::absolute(config_dir).string()},
                           {"started", fmt::format("{:%FT%TZ}", now)},
                           {"vehicles", cfg->fleet.vehicles.size()}}
                .dump(2);
  }

  const std::string grpc_listen = listen.empty() ? cfg->profile.grpc_listen : listen;
  log->info("rs_core starting", {{"profile", cfg->profile.name}, {"run_dir", run_dir.string()}, {"grpc", grpc_listen}});

  rs::app::AppOptions opts{*cfg, run_dir, log, levels, !no_tlog, bind_host, discovery_port};
  auto app = rs::app::GcsApp::create(std::move(opts));
  if (!app) {
    log->critical("startup failed", {{"error", app.error().describe()}});
    rs::flush_logs();
    return 1;
  }
  if (auto st = (*app)->start(); !st) {
    log->critical("startup failed", {{"error", st.error().describe()}});
    rs::flush_logs();
    return 1;
  }
  rs::api::GrpcServer server(**app);
  auto port = server.start(grpc_listen);
  if (!port) {
    log->critical("gRPC failed", {{"error", port.error().describe()}});
    (*app)->stop();
    rs::flush_logs();
    return 1;
  }
  std::cout << fmt::format("rs_core up: profile={} grpc={} run={}\n", cfg->profile.name, grpc_listen, run_dir.string())
            << std::flush;

  while (!g_stop) std::this_thread::sleep_for(std::chrono::milliseconds(100));

  log->info("shutdown requested");
  server.shutdown();
  (*app)->stop();
  log->info("rs_core stopped");
  rs::flush_logs();
  if (g_crash_fd >= 0) ::close(g_crash_fd);
  std::error_code rec;
  if (std::filesystem::file_size(crash_path, rec) == 0) std::filesystem::remove(crash_path, rec);
  return 0;
}
