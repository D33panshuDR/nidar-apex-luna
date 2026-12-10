#pragma once

#include "rs/comms/adapter.hpp"

namespace rs::comms {

// Stage A codec: plain MAVLink 2 frames. Keeps its own parser state and its own outgoing sequence
// counter, so per-link loss can be measured by the receiver. MAVLink signing: P1 hook only (TODO PL-1).
class RawMavlinkCodec final : public IFrameCodec {
 public:
  RawMavlinkCodec();
  Result<std::vector<uint8_t>> encode(const mavlink_message_t& msg) override;
  void decode(std::span<const uint8_t> bytes, const MessageSink& sink) override;
  bool can_encode(uint32_t msgid) const override;
  uint64_t decode_errors() const override { return decode_errors_; }

 private:
  mavlink_message_t rx_msg_{};
  mavlink_status_t rx_status_{};
  mavlink_status_t tx_status_{};
  uint64_t decode_errors_{0};
};

}  // namespace rs::comms
