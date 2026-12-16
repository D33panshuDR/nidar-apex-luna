#pragma once
/// @file frames.hpp
/// @brief LoRa backup-link frames: the fixed message set of ADR 0004 and ADR 0006 (docs/reference/protocol.md
/// section 3).
///
/// Every frame is at most 16 bytes plus a 4-byte MAC (HMAC-SHA256 truncated). Byte 0 is type (high nibble) and
/// flags (low nibble), byte 1 the sysid (sender for drone frames, target for GCS frames, 0 = every drone), byte 2
/// the sender's 8-bit frame counter, byte 3 the mode in every drone frame. Multi-byte fields are big-endian.
/// Positions in GOTO, TASK and REPORT are signed 16-bit decimetres from the mission origin (+-3276.7 m).
/// The Python twin is uav/rs_air/lora/frames.py; both are checked against protocol/lora/vectors.json.

#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>
#include <variant>
#include <vector>

#include "rs/common/error.hpp"
#include "rs/common/scheduler.hpp"

namespace rs::lora {

inline constexpr size_t kMacLen = 4;
inline constexpr size_t kMaxFrame = 16;
inline constexpr size_t kMaxSealed = kMaxFrame + kMacLen;

enum class FrameType : uint8_t {
  kStatusPos = 0x1,
  kStatusAux = 0x2,
  kAck = 0x3,
  kAlert = 0x4,
  kTaskStatus = 0x5,  ///< drone -> GCS: delivery task phase
  kReport = 0x6,      ///< drone -> GCS: geotagged target report
  kBeacon = 0x8,
  kCmd = 0x9,
  kGoto = 0xA,        ///< GCS -> drone: fly to a point (GUIDED, armed)
  kTask = 0xB,        ///< GCS -> delivery drone: start or abort a delivery
  kTargetAck = 0xC,   ///< GCS -> scout: report received
};

/// Commands the GCS can send over LoRa. kHold is ArduCopter BRAKE; kResume returns to the mode before a LoRa HOLD.
/// kGoto appears only in ACK frames, as the answer to a GOTO frame.
enum class Cmd : uint8_t { kRtl = 1, kHold = 2, kLand = 3, kResume = 4, kGoto = 5 };
/// +- range of a 16-bit decimetre position.
inline constexpr double kDmLimitM = 3276.7;
enum class CmdResult : uint8_t { kOk = 0, kFailed = 1, kUnsupported = 2, kNoFc = 3 };
enum class AlertCode : uint8_t { kFcFailsafe = 1, kBatteryLow = 2, kFcLost = 3 };

/// Low-nibble flags of every drone frame.
namespace drone_flags {
inline constexpr uint8_t kArmed = 1U << 0U;
inline constexpr uint8_t kIpOk = 1U << 1U;     ///< the drone hears the GCS over Wi-Fi
inline constexpr uint8_t kFcOk = 1U << 2U;     ///< rs_air hears the flight controller
inline constexpr uint8_t kFailsafe = 1U << 3U; ///< the flight controller reported a failsafe
}  // namespace drone_flags

/// Fields every drone frame carries.
struct DroneState {
  uint8_t sysid{0};
  uint8_t seq{0};
  uint8_t flags{0};
  uint8_t mode{0};  ///< ArduCopter custom_mode
  bool operator==(const DroneState&) const = default;
};

struct StatusPos {
  DroneState state;
  std::optional<uint8_t> battery_pct;
  std::optional<double> east_m;   ///< from the fleet mission origin, 2 m steps, +-4094 m; empty = no position
  std::optional<double> north_m;
  bool operator==(const StatusPos&) const = default;
};

struct StatusAux {
  DroneState state;
  std::optional<uint8_t> battery_pct;
  std::optional<double> alt_m;   ///< above home, 0.5 m steps, 0..127 m
  uint8_t gps_fix{0};
  std::optional<double> hdop;    ///< 0.5 steps, 0..7
  uint8_t phase{0};              ///< delivery phase
  uint8_t kits{0};               ///< loaded slots 0-3
  bool operator==(const StatusAux&) const = default;
};

struct Ack {
  DroneState state;
  Cmd cmd{Cmd::kRtl};
  CmdResult result{CmdResult::kOk};
  uint8_t cmd_id{0};
  bool operator==(const Ack&) const = default;
};

struct Alert {
  DroneState state;
  uint8_t code{0};
  uint8_t arg{0};
  bool operator==(const Alert&) const = default;
};

struct Beacon {
  uint8_t seq{0};
  bool app_ok{true};
  uint16_t slot_ms{250};    ///< 10 ms steps on the wire
  uint16_t window_ms{500};  ///< 10 ms steps on the wire
  uint8_t n_slots{0};
  bool operator==(const Beacon&) const = default;
};

struct Command {
  uint8_t seq{0};
  uint8_t target{0};  ///< sysid, 0 = every drone
  Cmd cmd{Cmd::kRtl};
  uint8_t cmd_id{0};
  bool operator==(const Command&) const = default;
};

struct TaskStatus {
  DroneState state;
  uint16_t task_id{0};
  uint8_t phase{0};   ///< RS_DELIVERY_STATUS.phase
  uint8_t reason{0};  ///< RS_DELIVERY_STATUS.reason
  uint8_t kits{0};
  bool operator==(const TaskStatus&) const = default;
};

struct Report {
  DroneState state;
  uint16_t report_seq{0};
  uint16_t track_id{0};
  double east_m{0};
  double north_m{0};
  double sigma_m{0};       ///< 0.1 m steps, at most 25.5 m
  uint8_t confidence{0};   ///< %
  uint8_t n_obs{0};
  uint8_t multiplicity{0}; ///< at most 15
  uint8_t age_s{0};        ///< seconds since the observation, at most 15
  bool operator==(const Report&) const = default;
};

struct Goto {
  uint8_t seq{0};
  uint8_t target{0};
  uint8_t cmd_id{0};
  double east_m{0};
  double north_m{0};
  double alt_m{0};  ///< above home, 0.1 m steps
  bool operator==(const Goto&) const = default;
};

struct Task {
  uint8_t seq{0};
  uint8_t target{0};
  bool abort{false};
  uint16_t task_id{0};
  uint16_t target_id{0};
  double east_m{0};
  double north_m{0};
  double drop_alt_m{0};
  uint16_t expiry_s{0};  ///< 0 = none
  bool operator==(const Task&) const = default;
};

struct TargetAck {
  uint8_t seq{0};
  uint8_t target{0};
  uint16_t report_seq{0};
  uint16_t target_id{0};
  uint8_t ack_state{0};  ///< RS_TARGET_ACK.state
  uint8_t reason{0};
  bool operator==(const TargetAck&) const = default;
};

using Frame = std::variant<StatusPos, StatusAux, Ack, Alert, TaskStatus, Report, Beacon, Command, Goto, Task, TargetAck>;

/// True for frames a GCS sends (beacon, command, goto, task, target ack).
bool is_gcs_frame(const Frame& f);
using Key = std::vector<uint8_t>;

/// @brief Encode a frame body (without the MAC). @return kInvalidArgument for a field that does not fit
[[nodiscard]] Result<std::vector<uint8_t>> encode(const Frame& f);
/// @brief Decode a frame body (MAC already checked). @return kInvalidArgument for unknown type, wrong length or field
[[nodiscard]] Result<Frame> decode(std::span<const uint8_t> body);

/// HMAC-SHA256(key, "RSL1" || body), first 4 bytes.
std::array<uint8_t, kMacLen> mac(std::span<const uint8_t> key, std::span<const uint8_t> body);
/// @brief body || MAC. @return kInvalidArgument if the body is longer than kMaxFrame bytes
[[nodiscard]] Result<std::vector<uint8_t>> seal(std::span<const uint8_t> key, std::span<const uint8_t> body);
/// @brief Check the MAC (constant time) and return the body. @return kInvalidArgument for a bad length or MAC
[[nodiscard]] Result<std::vector<uint8_t>> open_sealed(std::span<const uint8_t> key, std::span<const uint8_t> data);
/// @brief The link key from hex text. @return kConfig if not hex or shorter than 16 bytes
[[nodiscard]] Result<Key> parse_key(std::string_view hex);

/// @brief Replay and duplicate filter for one sender's 8-bit frame counter.
///
/// Fresh = 1..127 ahead of the last accepted seq (mod 256). After `resync` without a valid frame any seq is
/// accepted again (the sender restarted); a replay therefore needs that much silence on an already broken link.
class SeqWindow {
 public:
  explicit SeqWindow(Duration resync = std::chrono::seconds(10)) : resync_(resync) {}
  bool accept(uint8_t seq, TimePoint now);
  uint64_t rejected() const { return rejected_; }

 private:
  Duration resync_;
  std::optional<uint8_t> last_;
  TimePoint last_t_{};
  uint64_t rejected_{0};
};

}  // namespace rs::lora
