#include "mavlink_source.h"

#include <fcntl.h>
#include <glob.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iostream>
#include <mutex>

#include "clock_map.h"

namespace mavlink_min {
namespace {

// {msgid, crc_extra, full payload length incl. v2 extension fields}.
// crc_extra values are from the MAVLink common dialect; they were checked
// against pymavlink-generated frames (tests/test_mavlink.cpp).
struct MsgInfo {
  uint32_t id;
  uint8_t crc_extra;
  uint8_t len;
};
constexpr MsgInfo kMsgs[] = {
    {0, 50, 9},      // HEARTBEAT
    {24, 24, 52},    // GPS_RAW_INT
    {30, 39, 28},    // ATTITUDE
    {31, 246, 48},   // ATTITUDE_QUATERNION
    {32, 185, 28},   // LOCAL_POSITION_NED
    {33, 104, 28},   // GLOBAL_POSITION_INT
    {77, 143, 10},   // COMMAND_ACK
};
constexpr uint32_t kHeartbeat = 0, kGpsRaw = 24, kAttQ = 31, kLocalPos = 32, kGlobalPos = 33;

const MsgInfo* Find(uint32_t id) {
  for (const auto& m : kMsgs)
    if (m.id == id) return &m;
  return nullptr;
}

// X.25 CRC (MCRF4XX), as in MAVLink's checksum.h.
inline uint16_t CrcStep(uint8_t b, uint16_t crc) {
  uint8_t t = b ^ uint8_t(crc & 0xff);
  t ^= uint8_t(t << 4);
  return uint16_t((crc >> 8) ^ (uint16_t(t) << 8) ^ (uint16_t(t) << 3) ^ (t >> 4));
}

constexpr uint8_t kMagicV2 = 0xFD;
constexpr uint8_t kIncompatSigned = 0x01;

}  // namespace

void Parser::Feed(const uint8_t* data, size_t n) {
  buf_.insert(buf_.end(), data, data + n);
  size_t pos = 0;
  while (true) {
    while (pos < buf_.size() && buf_[pos] != kMagicV2) ++pos;
    if (buf_.size() - pos < 10) break;  // need the full header
    const uint8_t* f = &buf_[pos];
    size_t len = f[1];
    uint32_t msgid = f[7] | (uint32_t(f[8]) << 8) | (uint32_t(f[9]) << 16);
    const MsgInfo* info = Find(msgid);
    // Judge the header before waiting for the body: an unknown id or an impossible
    // length means this 0xFD was not a frame start, so resync instead of stalling.
    if (!info || len > info->len) {
      ++pos;
      continue;
    }
    size_t total = 10 + len + 2 + ((f[2] & kIncompatSigned) ? 13 : 0);
    if (buf_.size() - pos < total) break;  // wait for the rest
    uint16_t crc = 0xFFFF;
    for (size_t i = 1; i < 10 + len; ++i) crc = CrcStep(f[i], crc);
    crc = CrcStep(info->crc_extra, crc);
    uint16_t got = uint16_t(f[10 + len]) | (uint16_t(f[11 + len]) << 8);
    if (crc != got) {
      ++bad_crc_;
      ++pos;  // false magic byte inside other data: resync from the next byte
      continue;
    }
    Message m;
    m.msgid = msgid;
    m.sysid = f[5];
    m.compid = f[6];
    m.payload.assign(f + 10, f + 10 + len);
    m.payload.resize(info->len, 0);  // v2 trims trailing zero bytes
    ++good_;
    pos += total;
    cb_(m);
  }
  buf_.erase(buf_.begin(), buf_.begin() + pos);
  if (buf_.size() > 4096) buf_.clear();  // garbage guard
}

std::vector<uint8_t> BuildCommandLong(uint8_t src_sys, uint8_t src_comp, uint8_t seq, uint8_t target_sys,
                                      uint8_t target_comp, uint16_t command, const float params[7]) {
  // Wire order: 7 floats, command u16, target_system, target_component, confirmation.
  uint8_t payload[33];
  std::memcpy(payload, params, 28);
  payload[28] = command & 0xff;
  payload[29] = command >> 8;
  payload[30] = target_sys;
  payload[31] = target_comp;
  payload[32] = 0;
  size_t len = 33;
  while (len > 1 && payload[len - 1] == 0) --len;  // v2 trims trailing zeros
  std::vector<uint8_t> f = {kMagicV2, uint8_t(len), 0, 0, seq, src_sys, src_comp, 76, 0, 0};
  f.insert(f.end(), payload, payload + len);
  uint16_t crc = 0xFFFF;
  for (size_t i = 1; i < f.size(); ++i) crc = CrcStep(f[i], crc);
  crc = CrcStep(152, crc);  // COMMAND_LONG crc_extra
  f.push_back(crc & 0xff);
  f.push_back(crc >> 8);
  return f;
}

namespace {
inline Quat Mul(const Quat& a, const Quat& b) {
  return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
          a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}
}  // namespace

Quat NedFrdToEnuFlu(const Quat& q) {
  const double h = std::sqrt(0.5);
  const Quat enu_ned{0, h, h, 0};  // NED -> ENU: 180 deg about (1,1,0)/sqrt2
  const Quat frd_flu{0, 1, 0, 0};  // FRD -> FLU: 180 deg about x
  Quat r = Mul(Mul(enu_ned, q), frd_flu);
  double n = std::sqrt(r.w * r.w + r.x * r.x + r.y * r.y + r.z * r.z);
  if (n == 0) return {1, 0, 0, 0};
  if (r.w < 0) n = -n;  // canonical sign (w >= 0): keeps the stream continuous for slerp
  return {r.w / n, r.x / n, r.y / n, r.z / n};
}

void BootClockMap::Observe(uint32_t boot_ms, int64_t arrival_ns) {
  if (boot_ms < last_boot_ms_ && last_boot_ms_ - boot_ms > 0x80000000u) boot_wraps_ns_ += (int64_t(1) << 32) * 1'000'000;
  last_boot_ms_ = boot_ms;
  int64_t off = arrival_ns - (int64_t(boot_ms) * 1'000'000 + boot_wraps_ns_);
  if (!ready_) {
    mins_.assign(1, off);
    bucket_start_ = arrival_ns;
    offset_ = off;
    ready_ = true;
    return;
  }
  if (arrival_ns - bucket_start_ >= bucket_ns_) {
    mins_.push_back(off);
    if (int(mins_.size()) > n_) mins_.erase(mins_.begin());
    bucket_start_ = arrival_ns;
  } else {
    mins_.back() = std::min(mins_.back(), off);
  }
  offset_ = *std::min_element(mins_.begin(), mins_.end());
}

int64_t BootClockMap::ToHost(uint32_t boot_ms) const {
  if (!ready_) return 0;
  return int64_t(boot_ms) * 1'000'000 + boot_wraps_ns_ + offset_;
}

}  // namespace mavlink_min

// ---------------------------------------------------------------------------

namespace {
template <typename T>
T Rd(const std::vector<uint8_t>& p, size_t off) {
  T v;
  std::memcpy(&v, &p[off], sizeof(T));  // MAVLink is little-endian; so is every target we run on
  return v;
}
}  // namespace

struct MavlinkSource::Impl {
  MavlinkOptions opt;
  PoseSources* sink;
  std::atomic<bool> stop{false};
  std::thread th;
  mutable std::mutex stats_m;
  MavlinkStats stats;

  int fd = -1;
  uint8_t seq = 0;
  uint8_t target_sys = 0, target_comp = 0;
  bool have_target = false;
  mavlink_min::BootClockMap clock;

  // Latest local position (NED) and velocity, to place the vehicle at each attitude stamp.
  bool have_pos = false;
  int64_t pos_t_ns = 0;
  double pn = 0, pe = 0, pd = 0, vn = 0, ve = 0, vd = 0;
  int gps_fix = 0;
  std::ofstream log;
  int64_t last_flush = 0;

  template <typename... A>
  void Log(const char* msg, int64_t t_ns, uint32_t boot_ms, A... v) {
    if (!log.is_open()) return;
    char line[256];
    int n = std::snprintf(line, sizeof(line), "%s,%lld,%u", msg, (long long)t_ns, boot_ms);
    double vals[] = {double(v)...};
    for (double x : vals) n += std::snprintf(line + n, sizeof(line) - size_t(n), ",%.9g", x);
    log << line << "\n";
  }

  // Transport, chosen from opt.device: "tcp:HOST:PORT" (SITL, mavlink-router TCP server),
  // "udpin:HOST:PORT" (listen; replies go to the last sender, like a mavlink-router UDP endpoint),
  // anything else = a serial/USB device path.
  enum class Kind { kSerial, kTcp, kUdpIn } kind = Kind::kSerial;
  sockaddr_storage peer{};
  socklen_t peer_len = 0;

  static bool SplitHostPort(const std::string& s, std::string* host, std::string* port) {
    size_t c = s.rfind(':');
    if (c == std::string::npos || c == 0 || c + 1 >= s.size()) return false;
    *host = s.substr(0, c);
    *port = s.substr(c + 1);
    return true;
  }

  int OpenSocket(const std::string& hostport, bool tcp) {
    std::string host, port;
    if (!SplitHostPort(hostport, &host, &port)) {
      std::cerr << "mavlink: bad address '" << hostport << "' (want HOST:PORT)\n";
      return -1;
    }
    addrinfo hints{};
    hints.ai_family = AF_INET;
    hints.ai_socktype = tcp ? SOCK_STREAM : SOCK_DGRAM;
    if (!tcp) hints.ai_flags = AI_PASSIVE;
    addrinfo* res = nullptr;
    if (getaddrinfo(host.c_str(), port.c_str(), &hints, &res) != 0 || !res) return -1;
    int s = ::socket(res->ai_family, res->ai_socktype, 0);
    if (s < 0) {
      freeaddrinfo(res);
      return -1;
    }
    bool ok;
    if (tcp) {
      ok = ::connect(s, res->ai_addr, res->ai_addrlen) == 0;  // blocking connect: Run() retries every 0.5 s
      int one = 1;
      if (ok) setsockopt(s, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    } else {
      int one = 1;
      setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
      ok = ::bind(s, res->ai_addr, res->ai_addrlen) == 0;
    }
    freeaddrinfo(res);
    if (!ok) {
      ::close(s);
      return -1;
    }
    fcntl(s, F_SETFL, fcntl(s, F_GETFL) | O_NONBLOCK);
    return s;
  }

  // "auto": the Pixhawk's USB MAVLink port (by-id names end in -if00; -if02 is its second port), else /dev/ttyACM0.
  static std::string ResolveAuto() {
    glob_t g{};
    std::string found = "/dev/ttyACM0";
    if (glob("/dev/serial/by-id/*-if00", 0, nullptr, &g) == 0 && g.gl_pathc > 0) found = g.gl_pathv[0];
    globfree(&g);
    return found;
  }

  bool Open() {
    const std::string d = opt.device == "auto" ? ResolveAuto() : opt.device;
    if (d.rfind("tcp:", 0) == 0) {
      kind = Kind::kTcp;
      fd = OpenSocket(d.substr(4), true);
      return fd >= 0;
    }
    if (d.rfind("udpin:", 0) == 0) {
      kind = Kind::kUdpIn;
      peer_len = 0;
      fd = OpenSocket(d.substr(6), false);
      return fd >= 0;
    }
    kind = Kind::kSerial;
    fd = ::open(d.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) return false;
    termios t;
    if (tcgetattr(fd, &t) == 0) {
      cfmakeraw(&t);
      speed_t sp = B115200;
      switch (opt.baud) {
        case 57600: sp = B57600; break;
        case 115200: sp = B115200; break;
        case 230400: sp = B230400; break;
        case 460800: sp = B460800; break;
        case 921600: sp = B921600; break;
        case 1500000: sp = B1500000; break;
      }
      cfsetispeed(&t, sp);
      cfsetospeed(&t, sp);
      t.c_cflag |= CLOCAL | CREAD;
      t.c_cc[VMIN] = 0;
      t.c_cc[VTIME] = 0;
      tcsetattr(fd, TCSANOW, &t);
    }
    return true;
  }

  // Returns bytes read; 0 = nothing (or an empty datagram); -1 = the link is gone.
  ssize_t ReadSome(uint8_t* buf, size_t cap) {
    ssize_t n;
    if (kind == Kind::kUdpIn) {
      sockaddr_storage from{};
      socklen_t len = sizeof(from);
      n = ::recvfrom(fd, buf, cap, 0, reinterpret_cast<sockaddr*>(&from), &len);
      if (n > 0) {
        peer = from;
        peer_len = len;
      }
      if (n >= 0) return n;
    } else {
      n = ::read(fd, buf, cap);
      if (n > 0) return n;
      if (n == 0) return -1;  // serial device gone or TCP peer closed
    }
    return (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) ? 0 : -1;
  }

  bool WriteAll(const std::vector<uint8_t>& f) {
    if (kind == Kind::kUdpIn) {
      if (peer_len == 0) return false;  // nobody heard yet
      return ::sendto(fd, f.data(), f.size(), 0, reinterpret_cast<const sockaddr*>(&peer), peer_len) >= 0;
    }
    return ::write(fd, f.data(), f.size()) >= 0 || errno == EAGAIN;
  }

  void Close() {
    if (fd >= 0) ::close(fd);
    fd = -1;
    have_target = false;
  }

  void RequestStreams() {
    if (!have_target || fd < 0) return;
    struct Req { uint32_t id; int hz; } reqs[] = {{31, opt.att_hz}, {32, opt.pos_hz}, {33, opt.gps_hz}, {24, 2}};
    for (const auto& r : reqs) {
      if (r.hz <= 0) continue;
      float p[7] = {float(r.id), 1e6f / float(r.hz), 0, 0, 0, 0, 0};  // MAV_CMD_SET_MESSAGE_INTERVAL
      auto f = mavlink_min::BuildCommandLong(1, 191, seq++, target_sys, target_comp, 511, p);
      if (!WriteAll(f)) return;
    }
  }

  void OnMessage(const mavlink_min::Message& m, int64_t arrival_ns) {
    using namespace mavlink_min;
    const auto& p = m.payload;
    if (m.msgid == kHeartbeat) {
      uint8_t autopilot = p[5];
      if (!have_target && m.compid == 1 && autopilot != 8 /*MAV_AUTOPILOT_INVALID*/) {
        target_sys = m.sysid;
        target_comp = m.compid;
        have_target = true;
        RequestStreams();
      }
      std::lock_guard<std::mutex> lk(stats_m);
      ++stats.heartbeats;
      return;
    }
    if (m.msgid == kGpsRaw) {
      std::lock_guard<std::mutex> lk(stats_m);
      gps_fix = p[28];
      stats.gps_fix_type = p[28];
      stats.gps_sats = p[29];
      Log("gps", arrival_ns, 0, Rd<int32_t>(p, 8) * 1e-7, Rd<int32_t>(p, 12) * 1e-7, Rd<int32_t>(p, 16) * 1e-3,
          p[28], p[29], Rd<uint16_t>(p, 20), Rd<uint16_t>(p, 22));
      return;
    }
    uint32_t boot_ms = Rd<uint32_t>(p, 0);  // time_boot_ms is the first field of the messages below
    clock.Observe(boot_ms, arrival_ns);
    int64_t t_ns = clock.ToHost(boot_ms);

    if (m.msgid == kLocalPos) {
      pn = Rd<float>(p, 4);
      pe = Rd<float>(p, 8);
      pd = Rd<float>(p, 12);
      vn = Rd<float>(p, 16);
      ve = Rd<float>(p, 20);
      vd = Rd<float>(p, 24);
      pos_t_ns = t_ns;
      have_pos = true;
      Log("lpos", t_ns, boot_ms, pn, pe, pd, vn, ve, vd);
      std::lock_guard<std::mutex> lk(stats_m);
      ++stats.local_pos;
    } else if (m.msgid == kAttQ) {
      Quat q_ned_frd{Rd<float>(p, 4), Rd<float>(p, 8), Rd<float>(p, 12), Rd<float>(p, 16)};
      Log("att", t_ns, boot_ms, q_ned_frd.w, q_ned_frd.x, q_ned_frd.y, q_ned_frd.z, Rd<float>(p, 20), Rd<float>(p, 24),
          Rd<float>(p, 28));
      PoseSample s;
      s.t_ns = t_ns;
      s.q_enu_body = NedFrdToEnuFlu(q_ned_frd);
      // One PoseSample carries position and attitude at one stamp: dead-reckon the
      // last position fix forward with its velocity to the attitude stamp. Stale
      // (>1 s) or never-received position becomes NaN rather than a wrong number.
      double dt = double(t_ns - pos_t_ns) * 1e-9;
      if (have_pos && std::fabs(dt) < 1.0) {
        s.p_enu = {pe + ve * dt, pn + vn * dt, -(pd + vd * dt)};
      } else {
        s.p_enu = {NAN, NAN, NAN};
      }
      sink->local.Push(s);
      std::lock_guard<std::mutex> lk(stats_m);
      ++stats.attitude;
    } else if (m.msgid == kGlobalPos) {
      double lat = Rd<int32_t>(p, 4) * 1e-7, lon = Rd<int32_t>(p, 8) * 1e-7;
      Log("gpos", t_ns, boot_ms, lat, lon, Rd<int32_t>(p, 12) * 1e-3, Rd<int32_t>(p, 16) * 1e-3, Rd<int16_t>(p, 20),
          Rd<int16_t>(p, 22), Rd<int16_t>(p, 24), Rd<uint16_t>(p, 26));
      if (gps_fix >= 3 && (lat != 0 || lon != 0)) {  // only with a real 3D fix
        GeoSample g;
        g.t_ns = t_ns;
        g.lat_deg = lat;
        g.lon_deg = lon;
        g.alt_m = Rd<int32_t>(p, 12) * 1e-3;
        g.rel_alt_m = Rd<int32_t>(p, 16) * 1e-3;
        sink->global.Push(g);
      }
      std::lock_guard<std::mutex> lk(stats_m);
      ++stats.global_pos;
    }
  }

  void Run() {
    int64_t last_req = 0;
    int64_t rx_ns = 0;
    int64_t last_data = 0;  // monotonic time of the last byte; the watchdog below reopens a link that goes silent
    mavlink_min::Parser parser([&](const mavlink_min::Message& m) { OnMessage(m, rx_ns); });
    uint8_t buf[2048];
    while (!stop) {
      if (fd < 0) {
        if (!Open()) {
          Close();
          std::this_thread::sleep_for(std::chrono::milliseconds(500));
          continue;
        }
        std::lock_guard<std::mutex> lk(stats_m);
        stats.connected = true;
        last_data = MonoNowNs();
      }
      // Watchdog: a USB CDC port can hang without any error (flaky cable or hub): reopen after 3 s of silence.
      // The autopilot streams attitude at 50 Hz, so silence means the link is dead, not that nothing happens.
      if (MonoNowNs() - last_data > 3'000'000'000LL) {
        std::cerr << "mavlink: no data for 3 s on " << opt.device << ", reopening\n";
        Close();
        std::lock_guard<std::mutex> lk(stats_m);
        stats.connected = false;
        ++stats.reconnects;
        continue;
      }
      pollfd pfd{fd, POLLIN, 0};
      int r = ::poll(&pfd, 1, 100);
      if (r > 0 && (pfd.revents & (POLLERR | POLLHUP | POLLNVAL))) r = -1;
      if (r < 0) {  // device vanished (USB re-enumeration, unplug)
        Close();
        std::lock_guard<std::mutex> lk(stats_m);
        stats.connected = false;
        ++stats.reconnects;
        continue;
      }
      if (r > 0) {
        ssize_t n = ReadSome(buf, sizeof(buf));
        rx_ns = RosNowNs();  // stamp the whole chunk on arrival, before parsing
        if (n > 0) {
          last_data = MonoNowNs();
          parser.Feed(buf, size_t(n));
        }
        else if (n < 0) {
          Close();
          std::lock_guard<std::mutex> lk(stats_m);
          stats.connected = false;
          ++stats.reconnects;
          continue;
        }
      }
      // (Re)request the streams every 5 s: cheap, and survives an autopilot reboot.
      int64_t now = MonoNowNs();
      if (now - last_req > 5'000'000'000LL) {
        RequestStreams();
        last_req = now;
      }
      if (log.is_open() && now - last_flush > 1'000'000'000LL) {  // keep at most ~1 s of data in memory
        log.flush();
        last_flush = now;
      }
      std::lock_guard<std::mutex> lk(stats_m);
      stats.bad_crc = parser.BadCrc();
    }
    if (log.is_open()) log.flush();
    Close();
  }
};

MavlinkSource::MavlinkSource(const MavlinkOptions& opt, PoseSources* sink) : impl_(new Impl) {
  impl_->opt = opt;
  impl_->sink = sink;
  if (!opt.pose_log.empty()) {
    impl_->log.open(opt.pose_log);
    impl_->log << "msg,t_host_ns,time_boot_ms,v1,v2,v3,v4,v5,v6,v7,v8\n";
  }
  impl_->th = std::thread([this] { impl_->Run(); });
}

MavlinkSource::~MavlinkSource() {
  impl_->stop = true;
  if (impl_->th.joinable()) impl_->th.join();
}

MavlinkStats MavlinkSource::Stats() const {
  std::lock_guard<std::mutex> lk(impl_->stats_m);
  return impl_->stats;
}
