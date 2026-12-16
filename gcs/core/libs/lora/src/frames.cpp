#include "rs/lora/frames.hpp"

#include <algorithm>
#include <cmath>

#include <fmt/format.h>
#include <openssl/crypto.h>
#include <openssl/evp.h>
#include <openssl/hmac.h>

namespace rs::lora {
namespace {

constexpr uint8_t kUnknown = 0xFF;
constexpr int kPosUnknown = -2048;
constexpr int kPosLimit = 2047;
constexpr double kPosUnit = 2.0;
constexpr double kAltUnit = 0.5;
constexpr std::array<uint8_t, 4> kMacLabel{'R', 'S', 'L', '1'};

// Round half to even, like Python's round(): both encoders must produce the same bytes.
long rint(double v) { return std::lrint(v); }

uint8_t batt(std::optional<uint8_t> v) { return v ? std::min<uint8_t>(*v, 100) : kUnknown; }
std::optional<uint8_t> batt_of(uint8_t b) { return b == kUnknown ? std::nullopt : std::optional<uint8_t>(b); }
int pos12(double m) { return static_cast<int>(std::clamp<long>(rint(m / kPosUnit), -kPosLimit, kPosLimit)); }
int signed12(uint32_t v) { return (v & 0x800U) ? static_cast<int>(v) - 0x1000 : static_cast<int>(v); }

std::vector<uint8_t> header(FrameType t, uint8_t flags, uint8_t sysid, uint8_t seq) {
  return {static_cast<uint8_t>((static_cast<uint8_t>(t) << 4U) | (flags & 0x0FU)), sysid, seq};
}

std::vector<uint8_t> drone_header(FrameType t, const DroneState& s) {
  auto b = header(t, s.flags, s.sysid, s.seq);
  b.push_back(s.mode);
  return b;
}

size_t length_of(FrameType t) {
  switch (t) {
    case FrameType::kStatusPos:
    case FrameType::kStatusAux:
    case FrameType::kTaskStatus: return 8;
    case FrameType::kAck:
    case FrameType::kAlert:
    case FrameType::kBeacon: return 6;
    case FrameType::kCmd: return 5;
    case FrameType::kReport: return 16;
    case FrameType::kGoto: return 10;
    case FrameType::kTask: return 15;
    case FrameType::kTargetAck: return 9;
  }
  return 0;
}

std::optional<FrameType> type_of(uint8_t nibble) {
  switch (nibble) {
    case 0x1: return FrameType::kStatusPos;
    case 0x2: return FrameType::kStatusAux;
    case 0x3: return FrameType::kAck;
    case 0x4: return FrameType::kAlert;
    case 0x5: return FrameType::kTaskStatus;
    case 0x6: return FrameType::kReport;
    case 0x8: return FrameType::kBeacon;
    case 0x9: return FrameType::kCmd;
    case 0xA: return FrameType::kGoto;
    case 0xB: return FrameType::kTask;
    case 0xC: return FrameType::kTargetAck;
    default: return std::nullopt;
  }
}

// Commands of a CMD frame; kGoto is valid only inside an ACK.
std::optional<Cmd> cmd_of(uint8_t v) {
  if (v >= 1 && v <= 4) return static_cast<Cmd>(v);
  return std::nullopt;
}
std::optional<Cmd> acked_cmd_of(uint8_t v) {
  if (v >= 1 && v <= 5) return static_cast<Cmd>(v);
  return std::nullopt;
}

std::unexpected<Error> bad(std::string msg) { return fail(ErrorCode::kInvalidArgument, std::move(msg)); }

void put16(std::vector<uint8_t>& b, uint16_t v) {
  b.push_back(static_cast<uint8_t>(v >> 8U));
  b.push_back(static_cast<uint8_t>(v));
}
uint16_t get16(std::span<const uint8_t> b, size_t at) { return static_cast<uint16_t>((b[at] << 8U) | b[at + 1]); }
double get_dm(std::span<const uint8_t> b, size_t at) { return static_cast<int16_t>(get16(b, at)) / 10.0; }

// Signed decimetres from the mission origin; refuses what does not fit rather than moving the point.
Status put_dm(std::vector<uint8_t>& b, double m, std::string_view what) {
  if (!(std::fabs(m) <= kDmLimitM)) return bad(fmt::format("{} {:.1f} m is beyond +-{} m of the mission origin", what, m, kDmLimitM));
  put16(b, static_cast<uint16_t>(static_cast<int16_t>(rint(m * 10))));
  return ok();
}
Status put_udm(std::vector<uint8_t>& b, double m, std::string_view what) {
  if (!(m >= 0 && m <= 6553.5)) return bad(fmt::format("{} {:.1f} m is not 0..6553.5", what, m));
  put16(b, static_cast<uint16_t>(rint(m * 10)));
  return ok();
}
uint8_t sat8(long v, long hi) { return static_cast<uint8_t>(std::clamp<long>(v, 0, hi)); }

}  // namespace

Result<std::vector<uint8_t>> encode(const Frame& f) {
  return std::visit(
      [](const auto& x) -> Result<std::vector<uint8_t>> {
        using T = std::decay_t<decltype(x)>;
        if constexpr (std::is_same_v<T, StatusPos>) {
          auto b = drone_header(FrameType::kStatusPos, x.state);
          b.push_back(batt(x.battery_pct));
          int e = kPosUnknown;
          int n = kPosUnknown;
          if (x.east_m && x.north_m) {
            e = pos12(*x.east_m);
            n = pos12(*x.north_m);
          }
          const uint32_t packed = ((static_cast<uint32_t>(e) & 0xFFFU) << 12U) | (static_cast<uint32_t>(n) & 0xFFFU);
          b.push_back(static_cast<uint8_t>(packed >> 16U));
          b.push_back(static_cast<uint8_t>(packed >> 8U));
          b.push_back(static_cast<uint8_t>(packed));
          return b;
        } else if constexpr (std::is_same_v<T, StatusAux>) {
          auto b = drone_header(FrameType::kStatusAux, x.state);
          b.push_back(batt(x.battery_pct));
          b.push_back(x.alt_m ? static_cast<uint8_t>(std::clamp<long>(rint(*x.alt_m / kAltUnit), 0, 254)) : kUnknown);
          const uint8_t hd = x.hdop ? static_cast<uint8_t>(std::clamp<long>(rint(*x.hdop * 2), 0, 14)) : 15;
          b.push_back(static_cast<uint8_t>((hd << 4U) | (x.gps_fix & 0x0FU)));
          b.push_back(static_cast<uint8_t>(((x.kits & 0x0FU) << 4U) | (x.phase & 0x0FU)));
          return b;
        } else if constexpr (std::is_same_v<T, Ack>) {
          auto b = drone_header(FrameType::kAck, x.state);
          b.push_back(static_cast<uint8_t>((static_cast<uint8_t>(x.cmd) << 4U) | (static_cast<uint8_t>(x.result) & 0x0FU)));
          b.push_back(x.cmd_id);
          return b;
        } else if constexpr (std::is_same_v<T, Alert>) {
          auto b = drone_header(FrameType::kAlert, x.state);
          b.push_back(x.code);
          b.push_back(x.arg);
          return b;
        } else if constexpr (std::is_same_v<T, TaskStatus>) {
          auto b = drone_header(FrameType::kTaskStatus, x.state);
          put16(b, x.task_id);
          b.push_back(static_cast<uint8_t>(((x.reason & 0x0FU) << 4U) | (x.phase & 0x0FU)));
          b.push_back(x.kits);
          return b;
        } else if constexpr (std::is_same_v<T, Report>) {
          auto b = drone_header(FrameType::kReport, x.state);
          put16(b, x.report_seq);
          put16(b, x.track_id);
          if (auto st = put_dm(b, x.east_m, "east"); !st) return fail(std::move(st.error()));
          if (auto st = put_dm(b, x.north_m, "north"); !st) return fail(std::move(st.error()));
          b.push_back(sat8(rint(x.sigma_m * 10), 255));
          b.push_back(std::min<uint8_t>(x.confidence, 100));
          b.push_back(x.n_obs);
          b.push_back(static_cast<uint8_t>((std::min<uint8_t>(x.multiplicity, 15) << 4U) | std::min<uint8_t>(x.age_s, 15)));
          return b;
        } else if constexpr (std::is_same_v<T, Goto>) {
          auto b = header(FrameType::kGoto, 0, x.target, x.seq);
          b.push_back(x.cmd_id);
          if (auto st = put_dm(b, x.east_m, "east"); !st) return fail(std::move(st.error()));
          if (auto st = put_dm(b, x.north_m, "north"); !st) return fail(std::move(st.error()));
          if (auto st = put_udm(b, x.alt_m, "alt"); !st) return fail(std::move(st.error()));
          return b;
        } else if constexpr (std::is_same_v<T, Task>) {
          auto b = header(FrameType::kTask, x.abort ? 1 : 0, x.target, x.seq);
          put16(b, x.task_id);
          put16(b, x.target_id);
          if (auto st = put_dm(b, x.east_m, "east"); !st) return fail(std::move(st.error()));
          if (auto st = put_dm(b, x.north_m, "north"); !st) return fail(std::move(st.error()));
          if (auto st = put_udm(b, x.drop_alt_m, "drop_alt"); !st) return fail(std::move(st.error()));
          put16(b, x.expiry_s);
          return b;
        } else if constexpr (std::is_same_v<T, TargetAck>) {
          auto b = header(FrameType::kTargetAck, 0, x.target, x.seq);
          put16(b, x.report_seq);
          put16(b, x.target_id);
          b.push_back(x.ack_state);
          b.push_back(x.reason);
          return b;
        } else if constexpr (std::is_same_v<T, Beacon>) {
          if (x.slot_ms / 10 > 255 || x.window_ms / 10 > 255) return bad("beacon slot/window longer than 2550 ms");
          auto b = header(FrameType::kBeacon, x.app_ok ? 1 : 0, 0, x.seq);
          b.push_back(static_cast<uint8_t>(x.slot_ms / 10));
          b.push_back(static_cast<uint8_t>(x.window_ms / 10));
          b.push_back(x.n_slots);
          return b;
        } else {
          static_assert(std::is_same_v<T, Command>);
          if (x.cmd == Cmd::kGoto) return bad("GOTO is its own frame type, not a CMD");
          auto b = header(FrameType::kCmd, 0, x.target, x.seq);
          b.push_back(static_cast<uint8_t>(x.cmd));
          b.push_back(x.cmd_id);
          return b;
        }
      },
      f);
}

Result<Frame> decode(std::span<const uint8_t> b) {
  if (b.size() < 3) return bad(fmt::format("frame of {} bytes is too short", b.size()));
  const auto t = type_of(static_cast<uint8_t>(b[0] >> 4U));
  if (!t) return bad(fmt::format("unknown frame type {}", b[0] >> 4U));
  if (b.size() != length_of(*t)) return bad(fmt::format("frame type {} must be {} bytes, got {}", b[0] >> 4U, length_of(*t), b.size()));
  const uint8_t flags = b[0] & 0x0FU;
  const uint8_t sysid = b[1];
  const uint8_t seq = b[2];
  switch (*t) {
    case FrameType::kBeacon:
      return Beacon{seq, (flags & 1U) != 0, static_cast<uint16_t>(b[3] * 10), static_cast<uint16_t>(b[4] * 10), b[5]};
    case FrameType::kCmd: {
      const auto c = cmd_of(b[3]);
      if (!c) return bad(fmt::format("unknown command {}", b[3]));
      return Command{seq, sysid, *c, b[4]};
    }
    case FrameType::kGoto: return Goto{seq, sysid, b[3], get_dm(b, 4), get_dm(b, 6), get16(b, 8) / 10.0};
    case FrameType::kTask:
      return Task{seq, sysid, (flags & 1U) != 0, get16(b, 3), get16(b, 5), get_dm(b, 7), get_dm(b, 9), get16(b, 11) / 10.0, get16(b, 13)};
    case FrameType::kTargetAck: return TargetAck{seq, sysid, get16(b, 3), get16(b, 5), b[7], b[8]};
    default: break;
  }
  const DroneState s{sysid, seq, flags, b[3]};
  switch (*t) {
    case FrameType::kStatusPos: {
      const uint32_t packed = (static_cast<uint32_t>(b[5]) << 16U) | (static_cast<uint32_t>(b[6]) << 8U) | b[7];
      const int e = signed12(packed >> 12U);
      const int n = signed12(packed & 0xFFFU);
      StatusPos p{s, batt_of(b[4]), std::nullopt, std::nullopt};
      if (!(e == kPosUnknown && n == kPosUnknown)) {
        p.east_m = e * kPosUnit;
        p.north_m = n * kPosUnit;
      }
      return p;
    }
    case FrameType::kStatusAux: {
      const uint8_t hd = b[6] >> 4U;
      return StatusAux{s,
                       batt_of(b[4]),
                       b[5] == kUnknown ? std::nullopt : std::optional<double>(b[5] * kAltUnit),
                       static_cast<uint8_t>(b[6] & 0x0FU),
                       hd == 15 ? std::nullopt : std::optional<double>(hd / 2.0),
                       static_cast<uint8_t>(b[7] & 0x0FU),
                       static_cast<uint8_t>(b[7] >> 4U)};
    }
    case FrameType::kAck: {
      const auto c = acked_cmd_of(static_cast<uint8_t>(b[4] >> 4U));
      const uint8_t r = b[4] & 0x0FU;
      if (!c || r > 3) return bad(fmt::format("bad ACK byte {:#04x}", b[4]));
      return Ack{s, *c, static_cast<CmdResult>(r), b[5]};
    }
    case FrameType::kAlert: return Alert{s, b[4], b[5]};
    case FrameType::kTaskStatus: return TaskStatus{s, get16(b, 4), static_cast<uint8_t>(b[6] & 0x0FU), static_cast<uint8_t>(b[6] >> 4U), b[7]};
    case FrameType::kReport:
      return Report{s, get16(b, 4), get16(b, 6), get_dm(b, 8), get_dm(b, 10), b[12] / 10.0, b[13], b[14],
                    static_cast<uint8_t>(b[15] >> 4U), static_cast<uint8_t>(b[15] & 0x0FU)};
    default: return bad("unreachable frame type");
  }
}

bool is_gcs_frame(const Frame& f) {
  return std::holds_alternative<Beacon>(f) || std::holds_alternative<Command>(f) || std::holds_alternative<Goto>(f) ||
         std::holds_alternative<Task>(f) || std::holds_alternative<TargetAck>(f);
}

std::array<uint8_t, kMacLen> mac(std::span<const uint8_t> key, std::span<const uint8_t> body) {
  std::vector<uint8_t> msg(kMacLabel.begin(), kMacLabel.end());
  msg.insert(msg.end(), body.begin(), body.end());
  std::array<uint8_t, EVP_MAX_MD_SIZE> out{};
  unsigned int len = 0;
  HMAC(EVP_sha256(), key.data(), static_cast<int>(key.size()), msg.data(), msg.size(), out.data(), &len);
  std::array<uint8_t, kMacLen> tag{};
  std::copy_n(out.begin(), kMacLen, tag.begin());
  return tag;
}

Result<std::vector<uint8_t>> seal(std::span<const uint8_t> key, std::span<const uint8_t> body) {
  if (body.size() > kMaxFrame) return bad(fmt::format("frame of {} bytes exceeds {}", body.size(), kMaxFrame));
  std::vector<uint8_t> out(body.begin(), body.end());
  const auto tag = mac(key, body);
  out.insert(out.end(), tag.begin(), tag.end());
  return out;
}

Result<std::vector<uint8_t>> open_sealed(std::span<const uint8_t> key, std::span<const uint8_t> data) {
  if (data.size() < kMacLen + 3 || data.size() > kMaxSealed) return bad(fmt::format("{} bytes is not a sealed frame", data.size()));
  const auto body = data.first(data.size() - kMacLen);
  const auto tag = mac(key, body);
  if (CRYPTO_memcmp(tag.data(), data.data() + body.size(), kMacLen) != 0) return bad("bad MAC");
  return std::vector<uint8_t>(body.begin(), body.end());
}

Result<Key> parse_key(std::string_view hex) {
  while (!hex.empty() && std::isspace(static_cast<unsigned char>(hex.front()))) hex.remove_prefix(1);
  while (!hex.empty() && std::isspace(static_cast<unsigned char>(hex.back()))) hex.remove_suffix(1);
  auto nib = [](char c) -> int {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
  };
  if (hex.size() % 2 != 0) return fail(ErrorCode::kConfig, "LoRa key must be hex");
  Key key;
  for (size_t i = 0; i < hex.size(); i += 2) {
    const int hi = nib(hex[i]);
    const int lo = nib(hex[i + 1]);
    if (hi < 0 || lo < 0) return fail(ErrorCode::kConfig, "LoRa key must be hex");
    key.push_back(static_cast<uint8_t>(hi * 16 + lo));
  }
  if (key.size() < 16) return fail(ErrorCode::kConfig, fmt::format("LoRa key must be at least 16 bytes, got {}", key.size()));
  return key;
}

bool SeqWindow::accept(uint8_t seq, TimePoint now) {
  const bool fresh = !last_ || now - last_t_ > resync_ || [&] {
    const uint8_t d = static_cast<uint8_t>(seq - *last_);
    return d >= 1 && d <= 127;
  }();
  if (!fresh) {
    ++rejected_;
    return false;
  }
  last_ = seq;
  last_t_ = now;
  return true;
}

}  // namespace rs::lora
