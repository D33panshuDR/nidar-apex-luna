#include "rs/comms/routing.hpp"

#include <algorithm>

namespace rs::comms {

std::string_view to_string(RouteMode m) {
  switch (m) {
    case RouteMode::kSend: return "SEND";
    case RouteMode::kReplicate: return "REPLICATE";
    case RouteMode::kQueue: return "QUEUE";
    case RouteMode::kDrop: return "DROP";
    case RouteMode::kNoRoute: return "NO_ROUTE";
  }
  return "?";
}

namespace {

bool has(std::span<const Transport> a, Transport t) { return std::find(a.begin(), a.end(), t) != a.end(); }

RouteDecision one(std::span<const Transport> a, Transport t) {
  if (!has(a, t)) return {RouteMode::kNoRoute, {}};
  return {RouteMode::kSend, {t}};
}

RouteDecision both(std::span<const Transport> a) {
  std::vector<Transport> ts;
  for (Transport t : {Transport::kIp, Transport::kLora, Transport::kSim}) {
    if (has(a, t)) ts.push_back(t);
  }
  if (ts.empty()) return {RouteMode::kNoRoute, {}};
  return {ts.size() == 1 ? RouteMode::kSend : RouteMode::kReplicate, ts};
}

// LoRa if present, else IP (C2 during recovery, everything in LoRa-only).
RouteDecision lora_first(std::span<const Transport> a) {
  if (has(a, Transport::kLora)) return {RouteMode::kSend, {Transport::kLora}};
  return one(a, Transport::kIp);
}

}  // namespace

RouteDecision DefaultRoutingPolicy::route(MessageClass cls, CompositeLinkState state,
                                          std::span<const Transport> a, bool reliable) const {
  using C = MessageClass;
  switch (state) {
    case CompositeLinkState::kIpHealthy:
      switch (cls) {
        case C::kSafetyAlert:
        case C::kSafetyCommand:
        case C::kStatus: return both(a);  // safety replicated; status keeps LoRa as warm standby
        default: return one(a, Transport::kIp);
      }
    case CompositeLinkState::kIpDegraded:
      switch (cls) {
        case C::kSafetyAlert:
        case C::kSafetyCommand:
        case C::kTaskCommand:
        case C::kResponse:
        case C::kStatus:
        case C::kTargetReport: return both(a);
        default: return one(a, Transport::kIp);
      }
    case CompositeLinkState::kLoraOnly:
      switch (cls) {
        case C::kTelemetry:
        case C::kDiagnostics: return {RouteMode::kDrop, {}};
        case C::kConfig: return {RouteMode::kNoRoute, {}};
        default: {
          RouteDecision d = one(a, Transport::kLora);
          if (d.mode == RouteMode::kNoRoute && reliable) return {RouteMode::kQueue, {}};
          return d;
        }
      }
    case CompositeLinkState::kNoLink:
      switch (cls) {
        case C::kSafetyAlert:
        case C::kSafetyCommand:
        case C::kStatus:
        case C::kTaskCommand:
        case C::kResponse: return reliable ? RouteDecision{RouteMode::kQueue, {}} : both(a);
        case C::kTargetReport: return {RouteMode::kQueue, {}};
        case C::kTelemetry:
        case C::kDiagnostics: return {RouteMode::kDrop, {}};
        case C::kConfig: return {RouteMode::kNoRoute, {}};
      }
      break;
    case CompositeLinkState::kIpRecovering:
      switch (cls) {
        case C::kSafetyAlert:
        case C::kSafetyCommand:
        case C::kResponse:
        case C::kStatus: return both(a);
        case C::kTaskCommand: return lora_first(a);  // LoRa until reconciliation (stage B+), IP otherwise
        default: return one(a, Transport::kIp);
      }
  }
  return {RouteMode::kNoRoute, {}};
}

}  // namespace rs::comms
