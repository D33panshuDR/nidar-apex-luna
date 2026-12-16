#pragma once
// Per-transport link health (doc 09 §4, ip_lora §D.6) and the composite S1..S5 state machine.

#include <deque>
#include <map>
#include <optional>
#include <string>

#include "rs/common/config.hpp"
#include "rs/comms/types.hpp"

namespace rs::comms {

class LinkHealthMonitor {
 public:
  LinkHealthMonitor(const CommsPolicy& policy, Transport transport, std::string adapter_name);

  void on_rx(TimePoint now, const mavlink_message_t& msg);
  void on_tx() { ++tx_msgs_; }
  void on_tx_error() { ++tx_errors_; }
  /// A TIMESYNC request was sent / answered: the only proof that the GCS -> vehicle direction works.
  void on_probe(TimePoint now);
  void on_rtt_sample(TimePoint now, double ms);
  void set_adapter_fault(bool fault) { adapter_fault_ = fault; }
  void set_decode_errors(uint64_t n) { decode_errors_ = n; }

  // Re-evaluates the state (with hysteresis) and returns it.
  TransportState evaluate(TimePoint now);
  TransportState state() const { return state_; }
  TransportHealth snapshot(TimePoint now) const;
  double loss_pct(TimePoint now) const;
  std::optional<double> rtt_ms() const;
  UplinkState uplink(TimePoint now) const;

 private:
  struct Bucket {
    TimePoint start;
    uint64_t expected{0};
    uint64_t received{0};
  };
  double down_after_s() const;
  const CommsPolicy& policy_;
  Transport transport_;
  std::string adapter_name_;
  TransportState state_{TransportState::kDown};
  std::optional<TimePoint> last_rx_;
  std::optional<TimePoint> rx_since_;       // start of the current uninterrupted rx run
  std::optional<TimePoint> good_since_;     // DEGRADED -> UP hysteresis
  std::map<uint16_t, uint8_t> last_seq_;    // (sysid << 8 | compid) -> last seq
  std::deque<Bucket> buckets_;
  std::deque<double> rtts_;
  std::optional<TimePoint> probing_since_;
  std::optional<TimePoint> last_reply_;
  uint64_t rx_msgs_{0};
  uint64_t tx_msgs_{0};
  uint64_t tx_errors_{0};
  uint64_t decode_errors_{0};
  bool adapter_fault_{false};
};

// S1 IP_HEALTHY, S2 IP_DEGRADED, S3 LORA_ONLY, S4 NO_LINK, S5 IP_RECOVERING.
class CompositeLinkStateMachine {
 public:
  explicit CompositeLinkStateMachine(const CommsPolicy& policy) : policy_(policy) {}
  // `lora` empty = no LoRa transport registered (stage A).
  CompositeLinkState update(TimePoint now, TransportState ip, std::optional<TransportState> lora,
                            bool reconciled = true);
  CompositeLinkState state() const { return state_; }

 private:
  const CommsPolicy& policy_;
  CompositeLinkState state_{CompositeLinkState::kNoLink};
  TimePoint recovering_since_{};
};

}  // namespace rs::comms
