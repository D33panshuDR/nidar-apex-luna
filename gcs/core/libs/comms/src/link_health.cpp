#include "rs/comms/link_health.hpp"

#include <algorithm>
#include <vector>

namespace rs::comms {
namespace {
double secs(Duration d) { return std::chrono::duration<double>(d).count(); }
}  // namespace

// LoRa frames arrive once per TDMA cycle (seconds apart), so the IP threshold would flap it.
double LinkHealthMonitor::down_after_s() const {
  return transport_ == Transport::kLora ? policy_.lora_link_down_after_s : policy_.link_down_after_s;
}

LinkHealthMonitor::LinkHealthMonitor(const CommsPolicy& policy, Transport transport, std::string adapter_name)
    : policy_(policy), transport_(transport), adapter_name_(std::move(adapter_name)) {}

void LinkHealthMonitor::on_rx(TimePoint now, const mavlink_message_t& msg) {
  ++rx_msgs_;
  if (!last_rx_ || secs(now - *last_rx_) > down_after_s()) rx_since_ = now;
  last_rx_ = now;

  // 1 s buckets over the loss window.
  if (buckets_.empty() || secs(now - buckets_.back().start) >= 1.0) buckets_.push_back({now, 0, 0});
  while (!buckets_.empty() && secs(now - buckets_.front().start) > policy_.loss_window_s) buckets_.pop_front();

  const uint16_t key = static_cast<uint16_t>(msg.sysid << 8U | msg.compid);
  auto it = last_seq_.find(key);
  uint64_t expected = 1;
  if (it != last_seq_.end()) {
    const uint8_t gap = static_cast<uint8_t>(msg.seq - it->second);
    // A gap of 0 is a duplicate; a huge gap is most likely a sender restart: count it as one.
    expected = (gap == 0 || gap > 128) ? 1 : gap;
    it->second = msg.seq;
  } else {
    last_seq_.emplace(key, msg.seq);
  }
  buckets_.back().expected += expected;
  buckets_.back().received += 1;
}

void LinkHealthMonitor::on_probe(TimePoint now) {
  if (!probing_since_) probing_since_ = now;
}

void LinkHealthMonitor::on_rtt_sample(TimePoint now, double ms) {
  last_reply_ = now;
  rtts_.push_back(ms);
  while (rtts_.size() > 20) rtts_.pop_front();
}

std::optional<double> LinkHealthMonitor::rtt_ms() const {
  if (rtts_.empty()) return std::nullopt;
  std::vector<double> v(rtts_.begin(), rtts_.end());
  std::sort(v.begin(), v.end());
  return v[(v.size() * 95) / 100 == v.size() ? v.size() - 1 : (v.size() * 95) / 100];  // p95
}

UplinkState LinkHealthMonitor::uplink(TimePoint now) const {
  if (!last_rx_ || secs(now - *last_rx_) > down_after_s()) return UplinkState::kUnknown;
  if (last_reply_ && secs(now - *last_reply_) < policy_.uplink_timeout_s) return UplinkState::kOk;
  if (!probing_since_ || !rx_since_) return UplinkState::kUnknown;
  // Count only the time in which an answer was possible: we were asking and could hear the vehicle.
  TimePoint since = std::max(*probing_since_, *rx_since_);
  if (last_reply_) since = std::max(since, *last_reply_);
  return secs(now - since) >= policy_.uplink_timeout_s ? UplinkState::kBlocked : UplinkState::kUnknown;
}

double LinkHealthMonitor::loss_pct(TimePoint now) const {
  uint64_t exp = 0;
  uint64_t rcv = 0;
  for (const auto& b : buckets_) {
    if (secs(now - b.start) <= policy_.loss_window_s) {
      exp += b.expected;
      rcv += b.received;
    }
  }
  if (exp == 0) return 0.0;
  return 100.0 * static_cast<double>(exp - std::min(exp, rcv)) / static_cast<double>(exp);
}

TransportState LinkHealthMonitor::evaluate(TimePoint now) {
  const bool silent = !last_rx_ || secs(now - *last_rx_) > down_after_s();
  if (adapter_fault_ || silent) {
    state_ = TransportState::kDown;
    good_since_.reset();
    return state_;
  }
  if (uplink(now) == UplinkState::kBlocked) rtts_.clear();  // do not keep showing the last good round trip
  const double loss = loss_pct(now);
  const auto rtt = rtt_ms();
  const bool bad = loss > policy_.degraded_loss_pct || (rtt && *rtt > policy_.degraded_rtt_ms);
  const bool good = loss < policy_.recover_loss_pct && (!rtt || *rtt < policy_.degraded_rtt_ms / 2);

  switch (state_) {
    case TransportState::kDown:
      // Must hear the peer continuously for link_up_after_s before trusting it again.
      if (rx_since_ && secs(now - *rx_since_) >= policy_.link_up_after_s) {
        state_ = bad ? TransportState::kDegraded : TransportState::kUp;
      }
      break;
    case TransportState::kUp:
      if (bad) state_ = TransportState::kDegraded;
      break;
    case TransportState::kDegraded:
      if (good) {
        if (!good_since_) good_since_ = now;
        if (secs(now - *good_since_) >= policy_.recovering_hold_s) {
          state_ = TransportState::kUp;
          good_since_.reset();
        }
      } else {
        good_since_.reset();
      }
      break;
  }
  return state_;
}

TransportHealth LinkHealthMonitor::snapshot(TimePoint now) const {
  TransportHealth h;
  h.transport = transport_;
  h.adapter = adapter_name_;
  h.state = state_;
  h.loss_pct = loss_pct(now);
  h.rtt_ms = rtt_ms().value_or(-1.0);
  h.last_rx_age_s = last_rx_ ? secs(now - *last_rx_) : -1.0;
  h.rx_msgs = rx_msgs_;
  h.tx_msgs = tx_msgs_;
  h.tx_errors = tx_errors_;
  h.decode_errors = decode_errors_;
  h.uplink = uplink(now);
  return h;
}

CompositeLinkState CompositeLinkStateMachine::update(TimePoint now, TransportState ip,
                                                     std::optional<TransportState> lora, bool reconciled) {
  const bool lora_up = lora && *lora != TransportState::kDown;
  const CompositeLinkState prev = state_;
  if (ip == TransportState::kDown) {
    state_ = lora_up ? CompositeLinkState::kLoraOnly : CompositeLinkState::kNoLink;
    return state_;
  }
  // IP is up or degraded.
  const bool coming_back = prev == CompositeLinkState::kNoLink || prev == CompositeLinkState::kLoraOnly;
  if (coming_back) {
    state_ = CompositeLinkState::kIpRecovering;
    recovering_since_ = now;
    return state_;
  }
  if (prev == CompositeLinkState::kIpRecovering) {
    const bool held = std::chrono::duration<double>(now - recovering_since_).count() >= policy_.recovering_hold_s;
    if (!(held && reconciled && ip == TransportState::kUp)) return state_;
  }
  state_ = ip == TransportState::kUp ? CompositeLinkState::kIpHealthy : CompositeLinkState::kIpDegraded;
  return state_;
}

}  // namespace rs::comms
