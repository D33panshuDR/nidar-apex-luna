#pragma once
// CommsGateway: implements ICommsPipeline over any number of adapter bindings per peer (doc 09 §4).
// Stage A (P1) registers one IP binding per vehicle; LoRa adds a second binding without changes here.

#include <deque>
#include <map>
#include <memory>
#include <set>
#include <unordered_set>
#include <vector>

#include <nlohmann/json.hpp>

#include "rs/common/config.hpp"
#include "rs/common/events.hpp"
#include "rs/common/logger.hpp"
#include "rs/comms/adapter.hpp"
#include "rs/comms/link_health.hpp"
#include "rs/comms/pipeline.hpp"
#include "rs/comms/routing.hpp"

namespace rs::comms {

// Optional observer of every message in and out (tlog writer, debugging taps).
class IMessageTap {
 public:
  virtual ~IMessageTap() = default;
  virtual void on_message(PeerId peer, bool outgoing, const mavlink_message_t& msg) = 0;
};

struct AdapterBinding {
  std::unique_ptr<ITransportAdapter> adapter;
  std::unique_ptr<IFrameCodec> codec;
};

class CommsGateway final : public ICommsPipeline {
 public:
  CommsGateway(IScheduler& sched, const CommsPolicy& policy, std::unique_ptr<IRoutingPolicy> routing,
               std::shared_ptr<ILogger> log, IEventSink& events, uint8_t local_sysid, uint8_t local_compid);
  ~CommsGateway() override;

  /// @brief Register a peer. Before start() the adapters start with the gateway; after it they start now.
  /// @return kConflict if the sysid exists (also when disabled), kLinkDown if an adapter cannot start
  Status add_peer(PeerId id, std::string name, std::vector<AdapterBinding> bindings);
  /// @brief Stop (false) or restart (true) a peer's adapters. A disabled peer is NO_LINK, is not evaluated,
  /// and send() to it fails with kVehicleUnavailable. Used to remove a vehicle at runtime without
  /// destroying objects that queued handlers may still reference.
  Status set_peer_enabled(PeerId id, bool enabled);
  bool peer_enabled(PeerId id) const;
  /// @brief Expect another sysid from a peer, keeping its adapters (and the port they are bound to). Link health starts
  /// again and queued messages are dropped. @return kNotFound, or kConflict if `to` is a peer already
  Status renumber_peer(PeerId from, PeerId to);
  /// True if an autopilot with this sysid (not the peer's own) was heard on the peer's adapters within `within`.
  bool stranger_heard(PeerId id, uint8_t sysid, Duration within) const;
  /// Diagnostics for one peer: per-transport health, adapter counters, peer endpoint, unexpected sysids.
  nlohmann::json peer_diagnostics(PeerId id) const;
  void set_tap(IMessageTap* tap) { tap_ = tap; }

  Status start();
  void stop();

  // ICommsPipeline
  Result<MsgHandle> send(PeerId to, const mavlink_message_t& msg, const SendOptions& opts) override;
  Subscription subscribe(MessageFilter filter, MessageHandler handler) override;
  Subscription on_delivery(DeliveryHandler handler) override;
  Subscription on_link_state(LinkHandler handler) override;
  CompositeLinkState link_state(PeerId peer) const override;
  LinkReport link_report(PeerId peer) const override;
  std::chrono::milliseconds expected_rtt(PeerId peer, MessageClass cls) const override;
  bool can_route(PeerId peer, MessageClass cls) const override;

  // Dev / diagnostics.
  ITransportAdapter* adapter(PeerId peer, Transport t);
  nlohmann::json dump() const;
  void tick();  // evaluates link health; called by an internal 10 Hz timer, public for tests

 private:
  struct Binding {
    std::unique_ptr<ITransportAdapter> adapter;
    std::unique_ptr<IFrameCodec> codec;
    std::unique_ptr<LinkHealthMonitor> health;
    Transport transport;
    std::deque<uint64_t> probes;  // send times (ns) of unanswered TIMESYNC requests, oldest first
    TimePoint last_timesync{};
  };
  struct Queued {
    MsgHandle handle;
    mavlink_message_t msg;
    SendOptions opts;
    TimePoint expires;
  };
  struct Peer {
    PeerId id;
    std::string name;
    std::vector<Binding> bindings;
    std::unique_ptr<CompositeLinkStateMachine> composite;
    std::deque<Queued> queue;
    // Cross-transport duplicate suppression (only when > 1 binding): key -> first seen.
    std::map<uint64_t, TimePoint> seen;
    std::set<uint8_t> unexpected_sysids;
    std::map<uint8_t, TimePoint> strange_autopilots;  // unexpected sysid -> last autopilot heartbeat
    std::optional<TimePoint> own_sysid_rx;  // another GCS with our sysid was last heard then
    UplinkState uplink{UplinkState::kUnknown};  // last definite state (OK or BLOCKED), for change events
    uint64_t dup_cross_transport{0};
    uint64_t dropped_unexpected{0};
    bool enabled{true};
  };
  struct Sub {
    MessageFilter filter;
    MessageHandler handler;
    bool active{true};
  };

  Status start_peer(Peer& peer);
  void reset_link(Peer& peer);
  nlohmann::json peer_json(const Peer& p, TimePoint now) const;
  void on_frame(Peer& peer, Binding& b, std::span<const uint8_t> bytes);
  void on_message(Peer& peer, Binding& b, const mavlink_message_t& msg);
  bool is_duplicate(Peer& peer, const mavlink_message_t& msg);
  Result<MsgHandle> transmit(Peer& peer, MsgHandle h, const mavlink_message_t& msg, const SendOptions& opts);
  std::vector<Transport> available(const Peer& peer) const;
  void report_delivery(MsgHandle h, DeliveryStatus s);
  void send_timesync(Peer& peer, Binding& b);
  void update_uplink(Peer& peer);
  static UplinkState uplink_of(const Peer& peer, TimePoint now);
  void flush_queue(Peer& peer);
  Peer* find(PeerId id);
  const Peer* find(PeerId id) const;

  IScheduler& sched_;
  const CommsPolicy& policy_;
  std::unique_ptr<IRoutingPolicy> routing_;
  std::shared_ptr<ILogger> log_;
  IEventSink& events_;
  uint8_t local_sysid_;
  uint8_t local_compid_;
  IMessageTap* tap_{nullptr};
  std::map<uint8_t, std::unique_ptr<Peer>> peers_;
  std::vector<std::shared_ptr<Sub>> subs_;
  std::map<uint64_t, DeliveryHandler> delivery_handlers_;
  std::map<uint64_t, LinkHandler> link_handlers_;
  uint64_t next_handler_{1};
  MsgHandle next_handle_{1};
  std::unique_ptr<PeriodicTimer> tick_timer_;
  bool started_{false};
  std::shared_ptr<bool> alive_ = std::make_shared<bool>(true);
};

}  // namespace rs::comms
