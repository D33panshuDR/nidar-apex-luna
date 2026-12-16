// Maps a camera timestamp clock (CLOCK_MONOTONIC on Jetson: libargus
// sensor timestamps) onto ROS time (CLOCK_REALTIME, what MAVROS stamps
// with). The offset is re-estimated each call from a tight back-to-back
// read pair, keeping the pair with the smallest read window, so NTP/chrony
// slews of the realtime clock are tracked.
#pragma once
#include <time.h>

#include <cstdint>

inline int64_t NowNs(clockid_t clk) {
  timespec ts;
  clock_gettime(clk, &ts);
  return int64_t(ts.tv_sec) * 1'000'000'000 + ts.tv_nsec;
}

inline int64_t RosNowNs() { return NowNs(CLOCK_REALTIME); }
inline int64_t MonoNowNs() { return NowNs(CLOCK_MONOTONIC); }

// realtime - monotonic, measured with the least read jitter of 5 tries.
inline int64_t MonoToRealtimeOffsetNs() {
  int64_t best_offset = 0, best_window = INT64_MAX;
  for (int i = 0; i < 5; ++i) {
    int64_t m0 = MonoNowNs();
    int64_t r = RosNowNs();
    int64_t m1 = MonoNowNs();
    if (m1 - m0 < best_window) {
      best_window = m1 - m0;
      best_offset = r - (m0 + (m1 - m0) / 2);
    }
  }
  return best_offset;
}
