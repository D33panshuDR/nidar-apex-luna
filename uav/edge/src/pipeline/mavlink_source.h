// Direct MAVLink v2 pose source: reads the Pixhawk's serial/USB port (or a TCP/UDP MAVLink endpoint), no ROS.
// Replaces MAVROS on small boards (a Jetson Nano's 4 GB is better spent on
// the detector). Dependency-free: termios + a hand-rolled frame parser.
//
// What it does:
//   * parses MAVLink v2 frames (CRC-checked, signed frames tolerated),
//   * asks the autopilot for the streams we need (ArduPilot sends only
//     HEARTBEAT on USB until asked): ATTITUDE_QUATERNION, LOCAL_POSITION_NED,
//     GLOBAL_POSITION_INT, GPS_RAW_INT, via MAV_CMD_SET_MESSAGE_INTERVAL,
//   * converts to the conventions pose_buffer.h documents (ENU world, FLU
//     body -- what MAVROS publishes), maps the FCU's time_boot_ms onto the
//     host clock, and pushes into PoseSources,
//   * reopens the port if the USB device re-enumerates.
#pragma once
#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "pose_buffer.h"

namespace mavlink_min {

struct Message {
  uint32_t msgid = 0;
  uint8_t sysid = 0, compid = 0;
  std::vector<uint8_t> payload;  // zero-extended to the message's full length (v2 trims trailing zeros)
};

// Incremental MAVLink v2 parser. Known messages only (the ones listed in
// mavlink_source.cpp); unknown ids cannot be CRC-checked and are dropped.
class Parser {
 public:
  using Callback = std::function<void(const Message&)>;
  explicit Parser(Callback cb) : cb_(std::move(cb)) {}
  void Feed(const uint8_t* data, size_t n);
  size_t BadCrc() const { return bad_crc_; }
  size_t Good() const { return good_; }

 private:
  Callback cb_;
  std::vector<uint8_t> buf_;
  size_t bad_crc_ = 0, good_ = 0;
};

// Builds a MAVLink v2 COMMAND_LONG frame (unsigned).
std::vector<uint8_t> BuildCommandLong(uint8_t src_sys, uint8_t src_comp, uint8_t seq, uint8_t target_sys,
                                      uint8_t target_comp, uint16_t command, const float params[7]);

// Body-frame attitude as MAVLink sends it (FRD in NED) -> MAVROS convention
// (FLU in ENU): q_enu_flu = q_enu_ned * q_ned_frd * q_frd_flu.
Quat NedFrdToEnuFlu(const Quat& q_ned_frd);

// Maps FCU time_boot_ms onto the host realtime clock. offset = min over a
// sliding window of (arrival - boot): the minimum is the sample with the
// least transport latency, so a constant link delay is the only residual.
class BootClockMap {
 public:
  explicit BootClockMap(int bucket_s = 1, int buckets = 10) : bucket_ns_(int64_t(bucket_s) * 1'000'000'000), n_(buckets) {}
  void Observe(uint32_t boot_ms, int64_t arrival_ns);
  int64_t ToHost(uint32_t boot_ms) const;  // 0 until the first Observe()
  bool Ready() const { return ready_; }

 private:
  int64_t bucket_ns_;
  int n_;
  bool ready_ = false;
  std::vector<int64_t> mins_;  // ring of per-bucket minimum offsets
  int64_t bucket_start_ = 0;
  int64_t offset_ = 0;
  uint32_t last_boot_ms_ = 0;
  int64_t boot_wraps_ns_ = 0;  // time_boot_ms wraps every 49.7 days: unwrap, cheap insurance
};

}  // namespace mavlink_min

struct MavlinkOptions {
  // "auto", a serial/USB device path, or "tcp:HOST:PORT" (SITL, mavlink-router TCP server), or
  // "udpin:HOST:PORT" (listen for a mavlink-router UDP endpoint; replies go to the last sender).
  // "auto" (default): the first /dev/serial/by-id/*-if00 USB device (the Pixhawk's MAVLink port), else /dev/ttyACM0.
  // A fixed by-id name only matches one board: the serial number differs on every Pixhawk.
  std::string device = "auto";
  int baud = 921600;      // ignored for USB CDC; set for a UART (e.g. /dev/ttyTHS1)
  int att_hz = 50;        // ATTITUDE_QUATERNION
  int pos_hz = 20;        // LOCAL_POSITION_NED
  int gps_hz = 10;        // GLOBAL_POSITION_INT
  // Full-rate raw log of every attitude / position / GPS message, one CSV line each:
  //   msg,t_host_ns,time_boot_ms,v1..v8   (t_host_ns = same realtime clock as video_frames.csv)
  //   att : q_w,q_x,q_y,q_z (NED/FRD as sent), rollspeed,pitchspeed,yawspeed rad/s
  //   lpos: x,y,z (NED m), vx,vy,vz m/s
  //   gpos: lat_deg,lon_deg,alt_msl_m,rel_alt_m, vx,vy,vz cm/s, hdg cdeg
  //   gps : lat_deg,lon_deg,alt_msl_m, fix_type,satellites,eph,epv   (arrival time; no boot time)
  std::string pose_log;
};

struct MavlinkStats {
  uint64_t attitude = 0, local_pos = 0, global_pos = 0, heartbeats = 0, bad_crc = 0, reconnects = 0;
  int gps_fix_type = -1;  // GPS_RAW_INT.fix_type: 3 = 3D fix
  int gps_sats = -1;
  bool connected = false;
};

class MavlinkSource {
 public:
  MavlinkSource(const MavlinkOptions& opt, PoseSources* sink);
  ~MavlinkSource();
  MavlinkStats Stats() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
