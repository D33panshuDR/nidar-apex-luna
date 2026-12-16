// Prints what the MavlinkSource is receiving from the autopilot: rates, the
// latest attitude (as roll/pitch/yaw) and position. Run it first on a new
// vehicle / link to confirm the streams before flying the pipeline.
//   mavlink_probe [--device /dev/ttyACM0] [--baud 921600] [--seconds 10]
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>

#include "clock_map.h"
#include "mavlink_source.h"

int main(int argc, char** argv) {
  MavlinkOptions o;
  int seconds = 10;
  for (int i = 1; i + 1 < argc; i += 2) {
    std::string a = argv[i];
    if (a == "--device") o.device = argv[i + 1];
    else if (a == "--baud") o.baud = std::stoi(argv[i + 1]);
    else if (a == "--seconds") seconds = std::stoi(argv[i + 1]);
  }
  PoseSources poses;
  MavlinkSource src(o, &poses);
  MavlinkStats prev;
  for (int s = 1; s <= seconds; ++s) {
    std::this_thread::sleep_for(std::chrono::seconds(1));
    MavlinkStats st = src.Stats();
    PoseSample p;
    GeoSample g;
    auto ls = poses.local.Lookup(RosNowNs() - 50'000'000, &p);
    auto gs = poses.global.Lookup(RosNowNs() - 200'000'000, &g);
    double yaw = 0, pitch = 0, roll = 0;
    if (ls == LookupStatus::kOk) {
      const Quat& q = p.q_enu_body;  // ENU/FLU: yaw is CCW from east
      roll = std::atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y));
      pitch = std::asin(std::max(-1.0, std::min(1.0, 2 * (q.w * q.y - q.z * q.x))));
      yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
    }
    std::printf("t=%2ds conn=%d  att %3llu Hz  pos %3llu Hz  gpos %3llu Hz  hb %llu  badcrc %llu  gps_fix=%d sats=%d | pose=%s",
                s, st.connected, (unsigned long long)(st.attitude - prev.attitude),
                (unsigned long long)(st.local_pos - prev.local_pos),
                (unsigned long long)(st.global_pos - prev.global_pos),
                (unsigned long long)(st.heartbeats - prev.heartbeats), (unsigned long long)st.bad_crc,
                st.gps_fix_type, st.gps_sats, ToString(ls));
    if (ls == LookupStatus::kOk)
      std::printf("  roll %6.1f pitch %6.1f yaw(ENU) %6.1f deg  p_enu=(%.2f,%.2f,%.2f)", roll * 57.2958,
                  pitch * 57.2958, yaw * 57.2958, p.p_enu.x, p.p_enu.y, p.p_enu.z);
    if (gs == LookupStatus::kOk) std::printf("  gps=(%.6f,%.6f) alt %.1f rel %.1f", g.lat_deg, g.lon_deg, g.alt_m, g.rel_alt_m);
    std::printf("\n");
    std::fflush(stdout);
    prev = st;
  }
  return 0;
}
