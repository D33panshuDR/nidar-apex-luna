#pragma once
// Comms pipeline vocabulary (architecture_v2 doc 09 §4).

#include <chrono>
#include <compare>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "rs/common/scheduler.hpp"
#include "rs/mavlink/mavlink.hpp"

namespace rs::comms {

enum class Transport : uint8_t { kIp, kLora, kSim };
std::string_view to_string(Transport t);

// Delivery semantics per class (ip_lora §D.4): drives routing, queueing and priorities.
enum class MessageClass : uint8_t {
  kSafetyAlert,    // C0 drone -> GCS
  kSafetyCommand,  // C1 HOLD / RTL / LAND, abort, recall
  kTaskCommand,    // C2 arm, takeoff, GUIDED target, drop
  kResponse,       // C3 COMMAND_ACK, RS_TARGET_ACK
  kStatus,         // C4 HEARTBEAT, beacons, compact status (latest value)
  kTargetReport,   // C5
  kTelemetry,      // C6 full-rate telemetry and stream requests (IP only)
  kConfig,         // C8 PARAM_*, MISSION_* (IP only)
  kDiagnostics,    // C9 TIMESYNC, logs (IP only, best effort)
};
std::string_view to_string(MessageClass c);

enum class TransportState : uint8_t { kUp, kDegraded, kDown };
std::string_view to_string(TransportState s);

enum class CompositeLinkState : uint8_t { kIpHealthy, kIpDegraded, kLoraOnly, kNoLink, kIpRecovering };
std::string_view to_string(CompositeLinkState s);

enum class DeliveryStatus : uint8_t { kQueued, kSent, kDelivered, kExpired, kNoRoute, kQueueFull, kRejected };
std::string_view to_string(DeliveryStatus s);

struct PeerId {
  uint8_t sysid{0};
  auto operator<=>(const PeerId&) const = default;
};

using MsgHandle = uint64_t;

struct SendOptions {
  MessageClass cls{MessageClass::kTaskCommand};
  std::chrono::milliseconds ttl{2000};
  bool reliable{false};  // stage B+: envelope ACK + retry until TTL; stage A ignores it
  std::string correlation_id;
};

struct RxMeta {
  std::optional<float> rssi_dbm;
  std::optional<float> snr_db;
};

struct InboundMessage {
  PeerId from;
  Transport via{Transport::kIp};
  mavlink_message_t msg{};
  TimePoint rx_time{};
  RxMeta meta;
};

// GCS -> vehicle direction, judged by TIMESYNC replies: telemetry can flow down while nothing gets up.
enum class UplinkState : uint8_t {
  kUnknown,  // nothing heard, or not probed for long enough yet
  kOk,       // the autopilot answered recently
  kBlocked,  // we hear the vehicle, but it has not answered for uplink_timeout_s
};
std::string_view to_string(UplinkState s);

struct TransportHealth {
  Transport transport{Transport::kIp};
  std::string adapter;
  TransportState state{TransportState::kDown};
  double loss_pct{0};
  double rtt_ms{-1};          // -1 = unknown
  double last_rx_age_s{-1};   // -1 = never
  uint64_t rx_msgs{0};
  uint64_t tx_msgs{0};
  uint64_t decode_errors{0};
  uint64_t tx_errors{0};
  UplinkState uplink{UplinkState::kUnknown};
};

struct LinkReport {
  CompositeLinkState state{CompositeLinkState::kNoLink};
  std::vector<TransportHealth> transports;
  UplinkState uplink{UplinkState::kUnknown};  // best of the transports
};

struct MessageFilter {
  std::optional<uint8_t> sysid;   // empty = any peer
  std::vector<uint32_t> msgids;   // empty = all messages
  bool matches(const mavlink_message_t& m) const;
};

// RAII handle: unsubscribes on destruction. Move-only.
class Subscription {
 public:
  Subscription() = default;
  explicit Subscription(std::function<void()> unsub) : unsub_(std::move(unsub)) {}
  ~Subscription() { reset(); }
  Subscription(Subscription&& o) noexcept : unsub_(std::move(o.unsub_)) { o.unsub_ = nullptr; }
  Subscription& operator=(Subscription&& o) noexcept {
    if (this != &o) {
      reset();
      unsub_ = std::move(o.unsub_);
      o.unsub_ = nullptr;
    }
    return *this;
  }
  Subscription(const Subscription&) = delete;
  Subscription& operator=(const Subscription&) = delete;
  void reset() {
    if (unsub_) {
      auto f = std::move(unsub_);
      unsub_ = nullptr;
      f();
    }
  }

 private:
  std::function<void()> unsub_;
};

}  // namespace rs::comms
