#pragma once
// Routing policy: message class x composite link state -> transports (doc 09 §5).

#include <span>
#include <vector>

#include "rs/comms/types.hpp"

namespace rs::comms {

enum class RouteMode : uint8_t {
  kSend,       // one transport (failover choice)
  kReplicate,  // all listed transports, same message
  kQueue,      // hold until a route exists or TTL (reliable messages only)
  kDrop,       // not worth sending now (latest-value / best-effort classes)
  kNoRoute,    // cannot be carried in this state; caller gets kNoRoute
};
std::string_view to_string(RouteMode m);

struct RouteDecision {
  RouteMode mode{RouteMode::kNoRoute};
  std::vector<Transport> transports;
};

class IRoutingPolicy {
 public:
  virtual ~IRoutingPolicy() = default;
  virtual RouteDecision route(MessageClass cls, CompositeLinkState state, std::span<const Transport> available,
                              bool reliable) const = 0;
};

// The default table of doc 09 §5, with one stage-A refinement: in NO_LINK, safety commands, task commands
// and heartbeats are still sent "blind" on every transport (UDP into the void is harmless, and a one-way
// link may still carry them); their owners (CommandService, HeartbeatService) handle retries.
class DefaultRoutingPolicy final : public IRoutingPolicy {
 public:
  RouteDecision route(MessageClass cls, CompositeLinkState state, std::span<const Transport> available,
                      bool reliable) const override;
};

}  // namespace rs::comms
