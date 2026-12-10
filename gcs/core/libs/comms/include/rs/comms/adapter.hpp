#pragma once
// Transport adapter contract (ip_lora §D.12, doc 09 §4). Adding a transport = a new adapter + codec.

#include <cstdint>
#include <functional>
#include <span>
#include <string>
#include <vector>

#include "rs/common/error.hpp"
#include "rs/comms/types.hpp"

namespace rs::comms {

struct TransportCapabilities {
  Transport transport{Transport::kIp};
  std::string name;
  size_t mtu{1200};
  double bitrate_bps{0};
  bool broadcast{false};
  bool scheduled{false};  // TDMA (LoRa)
};

enum class AdapterHealth : uint8_t { kOk, kDegraded, kFault, kResetting };
std::string_view to_string(AdapterHealth h);

struct AdapterStatus {
  AdapterHealth health{AdapterHealth::kOk};
  std::string detail;
  uint64_t rx_frames{0};
  uint64_t tx_frames{0};
  uint64_t rx_bytes{0};
  uint64_t tx_bytes{0};
  uint64_t tx_errors{0};
  std::string remote;  // current peer endpoint, e.g. "10.42.0.11:41321" ("" = not known yet)
};

// Transport-specific address, e.g. "udp:10.42.0.111:14555" or a LoRa EUI. Empty = the adapter's default peer.
struct TransportAddress {
  std::string value;
};

class ITransportAdapter {
 public:
  using FrameHandler = std::function<void(std::span<const uint8_t>, const TransportAddress& from, const RxMeta&)>;
  virtual ~ITransportAdapter() = default;
  virtual TransportCapabilities capabilities() const = 0;
  // Starts receiving; `on_rx` runs on the executor thread.
  virtual Status start(FrameHandler on_rx) = 0;
  // Non-blocking send. kLinkDown if the peer address is not known yet.
  virtual Status send(std::span<const uint8_t> frame, const TransportAddress& to) = 0;
  virtual AdapterStatus status() const = 0;
  virtual void stop() = 0;
};

// Frame codec, one instance per adapter binding (stage A: raw MAVLink; stage B+: envelope; LoRa: compact).
class IFrameCodec {
 public:
  using MessageSink = std::function<void(const mavlink_message_t&)>;
  virtual ~IFrameCodec() = default;
  virtual Result<std::vector<uint8_t>> encode(const mavlink_message_t& msg) = 0;
  // Feeds received bytes; calls `sink` for every complete, valid message.
  virtual void decode(std::span<const uint8_t> bytes, const MessageSink& sink) = 0;
  virtual bool can_encode(uint32_t msgid) const = 0;
  virtual uint64_t decode_errors() const = 0;
};

}  // namespace rs::comms
