// Record-only mode: camera video + per-frame capture times + full-rate Pixhawk log, no detector.
// Lightest and most robust way to collect flight data (no GPU, no model); the detector can be run
// later on the saved video. Same files as `nidar_pipeline --record`.
//   nidar_record --dir DIR [--duration S] [camera options as nidar_pipeline] [--mavlink-device D]
#include <sys/stat.h>

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <string>
#include <thread>

#include "camera_source.h"
#include "clock_map.h"
#include "mavlink_source.h"

static std::atomic<bool> g_stop{false};

int main(int argc, char** argv) try {
  CameraOptions co;
  MavlinkOptions mo;
  std::string dir;
  double duration = 0;
  bool flip_set = false;
  for (int i = 1; i + 1 < argc; i += 2) {
    std::string a = argv[i], v = argv[i + 1];
    if (a == "--dir") dir = v;
    else if (a == "--duration") duration = std::stod(v);
    else if (a == "--cam-width") co.width = std::stoi(v);
    else if (a == "--cam-height") co.height = std::stoi(v);
    else if (a == "--cam-fps") co.fps = std::stoi(v);
    else if (a == "--cam-flip") { co.flip_method = std::stoi(v); flip_set = true; }
    else if (a == "--cam-device") co.device = v;
    else if (a == "--cam-format") co.format = v;
    else if (a == "--cam-max-exposure-ms") co.max_exposure_ms = std::stod(v);
    else if (a == "--cam-latency-ms") co.latency_ms = std::stod(v);
    else if (a == "--mavlink-device") mo.device = v;
    else if (a == "--mavlink-baud") mo.baud = std::stoi(v);
    else { std::cerr << "unknown arg " << a << "\n"; return 2; }
  }
  if (dir.empty()) { std::cerr << "usage: nidar_record --dir DIR [--duration S] [--cam-*] [--mavlink-*]\n"; return 2; }
  if (!co.device.empty() && !flip_set) co.flip_method = 0;
  ::mkdir(dir.c_str(), 0775);
  co.record_dir = dir;
  mo.pose_log = dir + "/pose.csv";
  {
    std::ofstream m(dir + "/meta.json");
    m << "{\"started_realtime_ns\": " << RosNowNs() << ", \"mode\": \"record-only\", \"args\": [";
    for (int i = 0; i < argc; ++i) m << (i ? ", " : "") << "\"" << argv[i] << "\"";
    m << "]}\n";
  }
  std::signal(SIGINT, [](int) { g_stop = true; });
  std::signal(SIGTERM, [](int) { g_stop = true; });

  PoseSources poses;  // unused here; the reader still logs everything to pose.csv
  MavlinkSource mav(mo, &poses);
  CameraSource cam(co);
  std::cerr << "recording to " << dir << " (Ctrl-C to stop)\n";
  const int64_t t0 = MonoNowNs();
  while (!g_stop && (duration <= 0 || (MonoNowNs() - t0) / 1e9 < duration)) {
    std::this_thread::sleep_for(std::chrono::seconds(2));
    MavlinkStats ms = mav.Stats();
    std::fprintf(stderr, "[%5.0fs] mavlink conn=%d att=%llu lpos=%llu gpos=%llu gps_fix=%d sats=%d\n", (MonoNowNs() - t0) / 1e9,
                 ms.connected, (unsigned long long)ms.attitude, (unsigned long long)ms.local_pos,
                 (unsigned long long)ms.global_pos, ms.gps_fix_type, ms.gps_sats);
  }
  std::cerr << "stopping (finalising video)...\n";
  return 0;
} catch (const std::exception& e) {
  std::cerr << "error: " << e.what() << "\n";
  return 1;
}
