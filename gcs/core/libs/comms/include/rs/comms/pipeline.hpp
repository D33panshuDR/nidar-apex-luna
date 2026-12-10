#pragma once
// ICommsPipeline: the only communication interface vehicle / fleet / mission / safety code may use.
// It never reveals which transport carried a message (doc 09, "one rule above all").

#include <functional>

#include "rs/common/error.hpp"
#include "rs/comms/types.hpp"

namespace rs::comms {

class ICommsPipeline {
 public:
  using MessageHandler = std::function<void(const InboundMessage&)>;
  using DeliveryHandler = std::function<void(MsgHandle, DeliveryStatus)>;
  using LinkHandler = std::function<void(PeerId, CompositeLinkState, const LinkReport&)>;

  virtual ~ICommsPipeline() = default;

  // Routes `msg` to `to` according to its class and the current link state. Non-blocking.
  virtual Result<MsgHandle> send(PeerId to, const mavlink_message_t& msg, const SendOptions& opts) = 0;
  virtual Subscription subscribe(MessageFilter filter, MessageHandler handler) = 0;
  virtual Subscription on_delivery(DeliveryHandler handler) = 0;
  virtual Subscription on_link_state(LinkHandler handler) = 0;

  virtual CompositeLinkState link_state(PeerId peer) const = 0;
  virtual LinkReport link_report(PeerId peer) const = 0;
  // Round-trip estimate for the route `cls` would take now; CommandService derives ACK timeouts from it.
  virtual std::chrono::milliseconds expected_rtt(PeerId peer, MessageClass cls) const = 0;
  // False if `cls` cannot reach `peer` right now (e.g. kConfig while LoRa-only).
  virtual bool can_route(PeerId peer, MessageClass cls) const = 0;
};

}  // namespace rs::comms
