#include "rs/comms/gateway.hpp"

#include <algorithm>
#include <utility>

#include <fmt/format.h>

#include "rs/mavlink/util.hpp"

namespace rs::comms {

using namespace std::chrono_literals;

std::string_view to_string(Transport t) {
  switch (t) {
    case Transport::kIp: return "ip";
    case Transport::kLora: return "lora";
    case Transport::kSim: return "sim";
  }
  return "?";
}

std::string_view to_string(MessageClass c) {
  switch (c) {
    case MessageClass::kSafetyAlert: return "C0_SAFETY_ALERT";
    case MessageClass::kSafetyCommand: return "C1_SAFETY_COMMAND";
    case MessageClass::kTaskCommand: return "C2_TASK_COMMAND";
    case MessageClass::kResponse: return "C3_RESPONSE";
    case MessageClass::kStatus: return "C4_STATUS";
    case MessageClass::kTargetReport: return "C5_TARGET_REPORT";
    case MessageClass::kTelemetry: return "C6_TELEMETRY";
    case MessageClass::kConfig: return "C8_CONFIG";
    case MessageClass::kDiagnostics: return "C9_DIAGNOSTICS";
  }
  return "?";
}

std::string_view to_string(TransportState s) {
  switch (s) {
    case TransportState::kUp: return "UP";
    case TransportState::kDegraded: return "DEGRADED";
    case TransportState::kDown: return "DOWN";
  }
  return "?";
}

std::string_view to_string(CompositeLinkState s) {
  switch (s) {
    case CompositeLinkState::kIpHealthy: return "IP_HEALTHY";
    case CompositeLinkState::kIpDegraded: return "IP_DEGRADED";
    case CompositeLinkState::kLoraOnly: return "LORA_ONLY";
    case CompositeLinkState::kNoLink: return "NO_LINK";
    case CompositeLinkState::kIpRecovering: return "IP_RECOVERING";
  }
  return "?";
}

std::string_view to_string(UplinkState s) {
  switch (s) {
    case UplinkState::kUnknown: return "UNKNOWN";
    case UplinkState::kOk: return "OK";
    case UplinkState::kBlocked: return "BLOCKED";
  }
  return "?";
}

std::string_view to_string(DeliveryStatus s) {
  switch (s) {
    case DeliveryStatus::kQueued: return "QUEUED";
    case DeliveryStatus::kSent: return "SENT";
    case DeliveryStatus::kDelivered: return "DELIVERED";
    case DeliveryStatus::kExpired: return "EXPIRED";
    case DeliveryStatus::kNoRoute: return "NO_ROUTE";
    case DeliveryStatus::kQueueFull: return "QUEUE_FULL";
    case DeliveryStatus::kRejected: return "REJECTED";
  }
  return "?";
}

bool MessageFilter::matches(const mavlink_message_t& m) const {
  if (sysid && *sysid != m.sysid) return false;
  if (msgids.empty()) return true;
  return std::find(msgids.begin(), msgids.end(), m.msgid) != msgids.end();
}

CommsGateway::CommsGateway(IScheduler& sched, const CommsPolicy& policy, std::unique_ptr<IRoutingPolicy> routing,
                           std::shared_ptr<ILogger> log, IEventSink& events, uint8_t local_sysid, uint8_t local_compid)
    : sched_(sched), policy_(policy), routing_(std::move(routing)), log_(log->child({{"module", "comms"}})),
      events_(events), local_sysid_(local_sysid), local_compid_(local_compid) {}

CommsGateway::~CommsGateway() {
  *alive_ = false;
  stop();
}

Status CommsGateway::add_peer(PeerId id, std::string name, std::vector<AdapterBinding> bindings) {
  if (peers_.contains(id.sysid)) return fail(make_error(ErrorCode::kConflict, "duplicate peer").with("sysid", std::to_string(id.sysid)));
  if (bindings.empty()) return fail(ErrorCode::kInvalidArgument, "peer needs at least one adapter binding");
  auto p = std::make_unique<Peer>();
  p->id = id;
  p->name = std::move(name);
  p->composite = std::make_unique<CompositeLinkStateMachine>(policy_);
  for (auto& ab : bindings) {
    Binding b;
    const auto caps = ab.adapter->capabilities();
    b.transport = caps.transport;
    b.health = std::make_unique<LinkHealthMonitor>(policy_, caps.transport, caps.name);
    b.adapter = std::move(ab.adapter);
    b.codec = std::move(ab.codec);
    p->bindings.push_back(std::move(b));
  }
  Peer& ref = *p;
  peers_.emplace(id.sysid, std::move(p));
  if (started_) {
    if (auto st = start_peer(ref); !st) {
      for (auto& b : ref.bindings) b.adapter->stop();
      peers_.erase(id.sysid);
      return st;
    }
  }
  return ok();
}

Status CommsGateway::start_peer(Peer& peer) {
  for (auto& b : peer.bindings) {
    Peer* pp = &peer;
    Binding* bp = &b;
    std::weak_ptr<bool> alive = alive_;
    auto st = b.adapter->start([this, pp, bp, alive](std::span<const uint8_t> bytes, const TransportAddress&, const RxMeta&) {
      if (alive.expired() || !pp->enabled) return;
      on_frame(*pp, *bp, bytes);
    });
    if (!st) {
      return fail(make_error(ErrorCode::kLinkDown, "adapter failed to start")
                      .with("peer", peer.name)
                      .with("transport", std::string(to_string(b.transport)))
                      .caused_by(st.error()));
    }
    log_->info("adapter started", {{"peer", peer.name}, {"adapter", b.adapter->capabilities().name},
                                   {"transport", std::string(to_string(b.transport))}});
  }
  return ok();
}

Status CommsGateway::set_peer_enabled(PeerId id, bool enabled) {
  Peer* p = find(id);
  if (!p) return fail(make_error(ErrorCode::kNotFound, "unknown peer").with("sysid", std::to_string(id.sysid)));
  if (p->enabled == enabled) return ok();
  if (!enabled) {
    for (auto& b : p->bindings) b.adapter->stop();
    p->enabled = false;
    p->queue.clear();
    log_->info("peer disabled", {{"peer", p->name}});
    return ok();
  }
  reset_link(*p);
  p->enabled = true;
  if (started_) {
    if (auto st = start_peer(*p); !st) {
      p->enabled = false;
      return st;
    }
  }
  log_->info("peer enabled", {{"peer", p->name}});
  return ok();
}

void CommsGateway::reset_link(Peer& peer) {
  peer.composite = std::make_unique<CompositeLinkStateMachine>(policy_);
  for (auto& b : peer.bindings) {
    const auto caps = b.adapter->capabilities();
    b.health = std::make_unique<LinkHealthMonitor>(policy_, caps.transport, caps.name);
    b.probes.clear();
  }
  peer.uplink = UplinkState::kUnknown;
}

Status CommsGateway::renumber_peer(PeerId from, PeerId to) {
  auto it = peers_.find(from.sysid);
  if (it == peers_.end()) return fail(make_error(ErrorCode::kNotFound, "unknown peer").with("sysid", std::to_string(from.sysid)));
  if (peers_.contains(to.sysid)) return fail(make_error(ErrorCode::kConflict, "sysid already in use").with("sysid", std::to_string(to.sysid)));
  auto node = peers_.extract(it);
  node.key() = to.sysid;
  Peer& p = *node.mapped();
  p.id = to;
  p.queue.clear();
  p.unexpected_sysids.erase(to.sysid);
  p.strange_autopilots.clear();
  reset_link(p);
  peers_.insert(std::move(node));
  log_->info("peer renumbered", {{"peer", p.name}, {"from", std::to_string(from.sysid)}, {"to", std::to_string(to.sysid)}});
  return ok();
}

bool CommsGateway::stranger_heard(PeerId id, uint8_t sysid, Duration within) const {
  const Peer* p = find(id);
  if (!p) return false;
  const auto it = p->strange_autopilots.find(sysid);
  return it != p->strange_autopilots.end() && sched_.now() - it->second <= within;
}

bool CommsGateway::peer_enabled(PeerId id) const {
  const Peer* p = find(id);
  return p && p->enabled;
}

Status CommsGateway::start() {
  for (auto& [sysid, peer] : peers_) {
    if (!peer->enabled) continue;
    if (auto st = start_peer(*peer); !st) return st;
  }
  started_ = true;
  tick_timer_ = std::make_unique<PeriodicTimer>(sched_, 100ms, [this] { tick(); });
  return ok();
}

void CommsGateway::stop() {
  tick_timer_.reset();
  for (auto& [sysid, peer] : peers_) {
    for (auto& b : peer->bindings) b.adapter->stop();
  }
  started_ = false;
}

CommsGateway::Peer* CommsGateway::find(PeerId id) {
  auto it = peers_.find(id.sysid);
  return it == peers_.end() ? nullptr : it->second.get();
}

const CommsGateway::Peer* CommsGateway::find(PeerId id) const {
  auto it = peers_.find(id.sysid);
  return it == peers_.end() ? nullptr : it->second.get();
}

std::vector<Transport> CommsGateway::available(const Peer& peer) const {
  std::vector<Transport> ts;
  for (const auto& b : peer.bindings) ts.push_back(b.transport);
  return ts;
}

// ---------------------------------------------------------------- receive path
void CommsGateway::on_frame(Peer& peer, Binding& b, std::span<const uint8_t> bytes) {
  b.codec->decode(bytes, [&](const mavlink_message_t& m) { on_message(peer, b, m); });
  b.health->set_decode_errors(b.codec->decode_errors());
}

bool CommsGateway::is_duplicate(Peer& peer, const mavlink_message_t& m) {
  if (peer.bindings.size() < 2) return false;
  const TimePoint now = sched_.now();
  // Same frame received over two transports: identical (sysid, compid, seq, msgid, checksum).
  const uint64_t key = (static_cast<uint64_t>(m.compid) << 56U) | (static_cast<uint64_t>(m.seq) << 48U) |
                       (static_cast<uint64_t>(m.msgid & 0xffffffU) << 16U) | m.checksum;
  for (auto it = peer.seen.begin(); it != peer.seen.end();) {
    it = (now - it->second > 1s) ? peer.seen.erase(it) : std::next(it);
  }
  if (peer.seen.contains(key)) {
    ++peer.dup_cross_transport;
    return true;
  }
  peer.seen.emplace(key, now);
  return false;
}

void CommsGateway::on_message(Peer& peer, Binding& b, const mavlink_message_t& m) {
  if (m.sysid != peer.id.sysid) {
    // VEH-11: a frame from an unexpected system on this vehicle's endpoint (wrong SYSID_THISMAV, two drones
    // with the same sysid, crossed cables). Never mixed into the wrong vehicle.
    ++peer.dropped_unexpected;
    if (m.sysid == local_sysid_) peer.own_sysid_rx = sched_.now();
    if (m.msgid == MAVLINK_MSG_ID_HEARTBEAT && mavlink_msg_heartbeat_get_autopilot(&m) != MAV_AUTOPILOT_INVALID) {
      peer.strange_autopilots[m.sysid] = sched_.now();
    }
    if (peer.unexpected_sysids.insert(m.sysid).second) {
      const bool ours = m.sysid == local_sysid_;
      auto e = make_event(ours ? "DuplicateGcs" : "UnexpectedSysid", Severity::kError,
                          ours ? fmt::format("{}: another ground station uses our MAVLink sysid {}; the drone may drop our "
                                             "commands. Give it another sysid or block it in mavlink-router",
                                             peer.name, m.sysid)
                               : fmt::format("{} endpoint received sysid {} (expected {})", peer.name, m.sysid, peer.id.sysid));
      e.vehicle = peer.name;
      e.details = {{"expected", peer.id.sysid}, {"received", m.sysid}, {"transport", to_string(b.transport)}};
      events_.publish(std::move(e));
    }
    return;
  }
  const TimePoint now = sched_.now();
  b.health->on_rx(now, m);

  if (m.msgid == MAVLINK_MSG_ID_TIMESYNC) {
    mavlink_timesync_t ts;
    mavlink_msg_timesync_decode(&m, &ts);
    // Any outstanding request may be the one answered: on a slow link replies take longer than one period.
    const auto it = std::find(b.probes.begin(), b.probes.end(), static_cast<uint64_t>(ts.ts1));
    if (ts.tc1 != 0 && it != b.probes.end()) {
      const auto now_ns = static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count());
      b.health->on_rtt_sample(now, static_cast<double>(now_ns - *it) / 1e6);
      b.probes.erase(b.probes.begin(), it + 1);
    }
  }
  if (is_duplicate(peer, m)) return;
  if (tap_) tap_->on_message(peer.id, false, m);

  InboundMessage in;
  in.from = peer.id;
  in.via = b.transport;
  in.msg = m;
  in.rx_time = now;
  // Copy: handlers may subscribe/unsubscribe while we dispatch.
  const auto subs = subs_;
  for (const auto& s : subs) {
    if (s->active && s->filter.matches(m)) s->handler(in);
  }
}

// ---------------------------------------------------------------- send path
Result<MsgHandle> CommsGateway::send(PeerId to, const mavlink_message_t& msg, const SendOptions& opts) {
  Peer* peer = find(to);
  if (!peer) return fail(make_error(ErrorCode::kNotFound, "unknown peer").with("sysid", std::to_string(to.sysid)));
  if (!peer->enabled) return fail(make_error(ErrorCode::kVehicleUnavailable, "vehicle removed").with("peer", peer->name));
  const MsgHandle h = next_handle_++;
  return transmit(*peer, h, msg, opts);
}

Result<MsgHandle> CommsGateway::transmit(Peer& peer, MsgHandle h, const mavlink_message_t& msg, const SendOptions& opts) {
  const auto avail = available(peer);
  const RouteDecision d = routing_->route(opts.cls, peer.composite->state(), avail, opts.reliable);
  switch (d.mode) {
    case RouteMode::kNoRoute:
      report_delivery(h, DeliveryStatus::kNoRoute);
      return fail(make_error(ErrorCode::kNoRoute, "no route for this message class in the current link state")
                      .with("peer", peer.name)
                      .with("class", std::string(to_string(opts.cls)))
                      .with("link", std::string(to_string(peer.composite->state()))));
    case RouteMode::kDrop:
      report_delivery(h, DeliveryStatus::kExpired);
      return h;
    case RouteMode::kQueue:
      if (peer.queue.size() >= 64) {
        report_delivery(h, DeliveryStatus::kQueueFull);
        return fail(make_error(ErrorCode::kQueueFull, "send queue full").with("peer", peer.name));
      }
      peer.queue.push_back({h, msg, opts, sched_.now() + std::min<Duration>(opts.ttl, std::chrono::duration_cast<Duration>(std::chrono::duration<double>(policy_.queue_ttl_s)))});
      report_delivery(h, DeliveryStatus::kQueued);
      return h;
    case RouteMode::kSend:
    case RouteMode::kReplicate: break;
  }

  int sent = 0;
  std::optional<Error> last_err;
  for (auto& b : peer.bindings) {
    if (std::find(d.transports.begin(), d.transports.end(), b.transport) == d.transports.end()) continue;
    if (!b.codec->can_encode(msg.msgid)) continue;
    auto bytes = b.codec->encode(msg);
    if (!bytes) {
      last_err = bytes.error();
      continue;
    }
    auto st = b.adapter->send(*bytes, TransportAddress{});
    if (!st) {
      b.health->on_tx_error();
      last_err = st.error();
      continue;
    }
    b.health->on_tx();
    ++sent;
  }
  if (sent == 0) {
    report_delivery(h, DeliveryStatus::kNoRoute);
    Error e = make_error(ErrorCode::kLinkDown, "message could not be sent on any transport")
                  .with("peer", peer.name)
                  .with("msg", mav::msg_name(msg.msgid));
    if (last_err) e = std::move(e).caused_by(*last_err);
    return fail(std::move(e));
  }
  if (tap_) tap_->on_message(peer.id, true, msg);
  report_delivery(h, DeliveryStatus::kSent);
  return h;
}

void CommsGateway::report_delivery(MsgHandle h, DeliveryStatus s) {
  if (delivery_handlers_.empty()) return;
  std::weak_ptr<bool> alive = alive_;
  sched_.post([this, alive, h, s] {
    if (alive.expired()) return;
    for (const auto& [id, fn] : delivery_handlers_) fn(h, s);
  });
}

void CommsGateway::flush_queue(Peer& peer) {
  const TimePoint now = sched_.now();
  std::deque<Queued> q;
  q.swap(peer.queue);
  for (auto& item : q) {
    if (now >= item.expires) {
      report_delivery(item.handle, DeliveryStatus::kExpired);
      continue;
    }
    (void)transmit(peer, item.handle, item.msg, item.opts);
  }
}

// ---------------------------------------------------------------- subscriptions
Subscription CommsGateway::subscribe(MessageFilter filter, MessageHandler handler) {
  auto s = std::make_shared<Sub>(Sub{std::move(filter), std::move(handler), true});
  subs_.push_back(s);
  std::weak_ptr<bool> alive = alive_;
  std::weak_ptr<Sub> weak = s;
  return Subscription([this, alive, weak] {
    if (alive.expired()) return;
    if (auto sp = weak.lock()) {
      sp->active = false;
      std::erase(subs_, sp);
    }
  });
}

Subscription CommsGateway::on_delivery(DeliveryHandler handler) {
  const uint64_t id = next_handler_++;
  delivery_handlers_.emplace(id, std::move(handler));
  std::weak_ptr<bool> alive = alive_;
  return Subscription([this, alive, id] {
    if (!alive.expired()) delivery_handlers_.erase(id);
  });
}

Subscription CommsGateway::on_link_state(LinkHandler handler) {
  const uint64_t id = next_handler_++;
  link_handlers_.emplace(id, std::move(handler));
  std::weak_ptr<bool> alive = alive_;
  return Subscription([this, alive, id] {
    if (!alive.expired()) link_handlers_.erase(id);
  });
}

// ---------------------------------------------------------------- link state
void CommsGateway::send_timesync(Peer& peer, Binding& b) {
  const auto now_ns = static_cast<uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(sched_.now().time_since_epoch()).count());
  mavlink_message_t m;
  mavlink_msg_timesync_pack(local_sysid_, local_compid_, &m, 0, static_cast<int64_t>(now_ns));
  (void)peer;
  auto bytes = b.codec->encode(m);
  if (!bytes) return;
  if (b.adapter->send(*bytes, TransportAddress{})) {
    b.probes.push_back(now_ns);
    if (b.probes.size() > 10) b.probes.pop_front();
    b.health->on_probe(sched_.now());
    b.health->on_tx();
  }
}

UplinkState CommsGateway::uplink_of(const Peer& peer, TimePoint now) {
  UplinkState best = UplinkState::kUnknown;
  for (const auto& b : peer.bindings) {
    const auto u = b.health->uplink(now);
    if (u == UplinkState::kOk) return u;
    if (u == UplinkState::kBlocked) best = u;
  }
  return best;
}

void CommsGateway::update_uplink(Peer& peer) {
  const UplinkState now = uplink_of(peer, sched_.now());
  if (now == UplinkState::kUnknown || now == peer.uplink) return;
  const UplinkState before = std::exchange(peer.uplink, now);
  if (before == UplinkState::kUnknown && now == UplinkState::kOk) return;  // the normal start is not news
  const bool blocked = now == UplinkState::kBlocked;
  auto e = make_event("UplinkStateChanged", blocked ? Severity::kError : Severity::kInfo,
                      blocked ? fmt::format("{}: telemetry only - commands are not reaching the autopilot", peer.name)
                              : fmt::format("{}: commands reach the autopilot again", peer.name));
  e.vehicle = peer.name;
  e.details = {{"from", to_string(before)}, {"to", to_string(now)}};
  events_.publish(std::move(e));
}

void CommsGateway::tick() {
  const TimePoint now = sched_.now();
  const auto period = std::chrono::duration_cast<Duration>(std::chrono::duration<double>(policy_.timesync_period_s));
  for (auto& [sysid, peer] : peers_) {
    if (!peer->enabled) continue;
    std::optional<TransportState> ip;
    std::optional<TransportState> lora;
    for (auto& b : peer->bindings) {
      const auto st = b.adapter->status();
      b.health->set_adapter_fault(st.health == AdapterHealth::kFault);
      const TransportState s = b.health->evaluate(now);
      if (b.transport == Transport::kLora) {
        lora = s;
      } else if (!ip || s < *ip) {
        ip = s;  // best of the IP-like transports (kUp < kDegraded < kDown)
      }
      if (now - b.last_timesync >= period) {
        b.last_timesync = now;
        send_timesync(*peer, b);
      }
    }
    update_uplink(*peer);
    const CompositeLinkState before = peer->composite->state();
    const CompositeLinkState after = peer->composite->update(now, ip.value_or(TransportState::kDown), lora);
    if (after != before) {
      const LinkReport rep = link_report(peer->id);
      auto e = make_event("LinkStateChanged",
                          after == CompositeLinkState::kNoLink ? Severity::kWarn : Severity::kInfo,
                          fmt::format("{} link {} -> {}", peer->name, to_string(before), to_string(after)));
      e.vehicle = peer->name;
      nlohmann::json tj = nlohmann::json::array();
      for (const auto& th : rep.transports) {
        tj.push_back({{"transport", to_string(th.transport)}, {"state", to_string(th.state)},
                      {"loss_pct", th.loss_pct}, {"rtt_ms", th.rtt_ms}, {"last_rx_age_s", th.last_rx_age_s}});
      }
      e.details = {{"from", to_string(before)}, {"to", to_string(after)}, {"transports", tj}};
      events_.publish(std::move(e));
      for (const auto& [id, fn] : std::map<uint64_t, LinkHandler>(link_handlers_)) fn(peer->id, after, rep);
    }
    if (!peer->queue.empty() && after != CompositeLinkState::kNoLink) flush_queue(*peer);
    // Expire queued messages even while the link stays down.
    while (!peer->queue.empty() && now >= peer->queue.front().expires) {
      report_delivery(peer->queue.front().handle, DeliveryStatus::kExpired);
      peer->queue.pop_front();
    }
  }
}

CompositeLinkState CommsGateway::link_state(PeerId peer) const {
  const Peer* p = find(peer);
  return p && p->enabled ? p->composite->state() : CompositeLinkState::kNoLink;
}

LinkReport CommsGateway::link_report(PeerId peer) const {
  LinkReport r;
  const Peer* p = find(peer);
  if (!p || !p->enabled) return r;
  r.state = p->composite->state();
  for (const auto& b : p->bindings) r.transports.push_back(b.health->snapshot(sched_.now()));
  r.uplink = uplink_of(*p, sched_.now());
  return r;
}

std::chrono::milliseconds CommsGateway::expected_rtt(PeerId peer, MessageClass) const {
  const Peer* p = find(peer);
  if (!p) return 1000ms;
  if (p->composite->state() == CompositeLinkState::kLoraOnly) return 3000ms;  // ~1 TDMA superframe each way
  double best = -1;
  for (const auto& b : p->bindings) {
    if (b.transport == Transport::kLora) continue;
    if (auto r = b.health->rtt_ms()) best = best < 0 ? *r : std::min(best, *r);
  }
  if (best < 0) return 100ms;
  return std::max(50ms, std::chrono::milliseconds(static_cast<int64_t>(best)));
}

bool CommsGateway::can_route(PeerId peer, MessageClass cls) const {
  const Peer* p = find(peer);
  if (!p) return false;
  const auto avail = available(*p);
  const auto d = routing_->route(cls, p->composite->state(), avail, false);
  return d.mode == RouteMode::kSend || d.mode == RouteMode::kReplicate;
}

ITransportAdapter* CommsGateway::adapter(PeerId peer, Transport t) {
  Peer* p = find(peer);
  if (!p) return nullptr;
  for (auto& b : p->bindings) {
    if (b.transport == t) return b.adapter.get();
  }
  return nullptr;
}

nlohmann::json CommsGateway::peer_diagnostics(PeerId id) const {
  const Peer* p = find(id);
  if (!p) return nlohmann::json::object();
  return peer_json(*p, sched_.now());
}

nlohmann::json CommsGateway::dump() const {
  nlohmann::json j = nlohmann::json::object();
  const TimePoint now = sched_.now();
  for (const auto& [sysid, p] : peers_) j[p->name] = peer_json(*p, now);
  return j;
}

nlohmann::json CommsGateway::peer_json(const Peer& peer, TimePoint now) const {
  const Peer* p = &peer;
  {
    nlohmann::json pj;
    pj["sysid"] = p->id.sysid;
    pj["enabled"] = p->enabled;
    pj["unexpected_sysids"] = std::vector<int>(p->unexpected_sysids.begin(), p->unexpected_sysids.end());
    pj["state"] = to_string(p->enabled ? p->composite->state() : CompositeLinkState::kNoLink);
    pj["uplink"] = to_string(p->enabled ? uplink_of(*p, now) : UplinkState::kUnknown);
    pj["duplicate_gcs"] = p->own_sysid_rx && now - *p->own_sysid_rx < std::chrono::seconds(30);
    pj["queued"] = p->queue.size();
    pj["dup_cross_transport"] = p->dup_cross_transport;
    pj["dropped_unexpected_sysid"] = p->dropped_unexpected;
    for (const auto& b : p->bindings) {
      const auto h = b.health->snapshot(now);
      const auto st = b.adapter->status();
      pj["transports"].push_back({{"transport", to_string(h.transport)}, {"adapter", h.adapter},
                                  {"state", to_string(h.state)}, {"loss_pct", h.loss_pct}, {"rtt_ms", h.rtt_ms},
                                  {"last_rx_age_s", h.last_rx_age_s}, {"rx_msgs", h.rx_msgs}, {"tx_msgs", h.tx_msgs},
                                  {"decode_errors", h.decode_errors}, {"tx_errors", h.tx_errors},
                                  {"adapter_health", to_string(st.health)}, {"adapter_detail", st.detail},
                                  {"remote", st.remote}, {"rx_bytes", st.rx_bytes}, {"tx_bytes", st.tx_bytes}});
    }
    return pj;
  }
}

}  // namespace rs::comms
