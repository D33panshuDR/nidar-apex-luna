#include "rs/lora/hub.hpp"

#include <algorithm>
#include <set>

#include <fmt/format.h>

namespace rs::lora {
namespace {

using namespace std::chrono_literals;

constexpr int kGotoSends = 3;

// Window order: 0 = safety (commands, task aborts), 1 = mission (goto, task), 2 = acknowledgements.
int priority(const Frame& f) {
  if (std::holds_alternative<Command>(f)) return 0;
  if (const auto* t = std::get_if<Task>(&f)) return t->abort ? 0 : 1;
  if (std::holds_alternative<Goto>(f)) return 1;
  return 2;
}

// Frames of the same kind for one vehicle replace each other in the queue.
bool same_kind(const Frame& a, const Frame& b) {
  if (a.index() != b.index()) return false;
  if (const auto* c = std::get_if<Command>(&a)) return c->cmd == std::get<Command>(b).cmd;
  return true;
}

void set_seq(Frame& f, uint8_t seq) {
  std::visit(
      [seq](auto& x) {
        if constexpr (requires { x.target; }) x.seq = seq;
      },
      f);
}

std::string eui_text(const Eui& e) {
  return fmt::format("{:02X}:{:02X}:{:02X}:{:02X}:{:02X}:{:02X}:{:02X}:{:02X}", e[0], e[1], e[2], e[3], e[4], e[5], e[6], e[7]);
}

class LoraPeerAdapter final : public comms::ITransportAdapter {
 public:
  LoraPeerAdapter(LoraHub& hub, uint8_t sysid, std::string name) : hub_(hub), sysid_(sysid), name_(std::move(name)) {}
  ~LoraPeerAdapter() override { stop(); }
  LoraPeerAdapter(const LoraPeerAdapter&) = delete;
  LoraPeerAdapter& operator=(const LoraPeerAdapter&) = delete;

  comms::TransportCapabilities capabilities() const override {
    return {comms::Transport::kLora, name_, kMaxFrame, 5470.0 /* SF7/BW125 raw bit rate */, true, true};
  }
  Status start(FrameHandler on_rx) override {
    hub_.attach(sysid_, std::move(on_rx));
    started_ = true;
    return ok();
  }
  Status send(std::span<const uint8_t> frame, const comms::TransportAddress&) override {
    if (!started_) return fail(ErrorCode::kLinkDown, "LoRa adapter stopped");
    return hub_.queue(sysid_, frame);
  }
  comms::AdapterStatus status() const override { return hub_.adapter_status(sysid_); }
  void stop() override {
    if (!started_) return;
    started_ = false;
    hub_.detach(sysid_);
  }

 private:
  LoraHub& hub_;
  uint8_t sysid_;
  std::string name_;
  bool started_{false};
};

}  // namespace

LoraHub::LoraHub(IScheduler& sched, std::unique_ptr<ILoraRadio> radio, Key key, const LoraPolicy& pol, std::shared_ptr<ILogger> log)
    : sched_(sched), radio_(std::move(radio)), key_(std::move(key)), pol_(pol), log_(log->child({{"module", "lora"}})) {}

LoraHub::~LoraHub() {
  *alive_ = false;
  stop();
}

Status LoraHub::start() {
  std::weak_ptr<bool> alive = alive_;
  if (auto st = radio_->start([this, alive](LoraRx rx) {
        if (!alive.expired()) on_rx(std::move(rx));
      });
      !st) {
    return st;
  }
  started_ = true;
  restart_timer();
  log_->info("lora hub started", {{"slots", std::to_string(n_slots_)}, {"slot_ms", std::to_string(pol_.slot_ms)},
                                  {"window_ms", std::to_string(pol_.window_ms)}});
  return ok();
}

void LoraHub::stop() {
  timer_.reset();
  if (started_) radio_->stop();
  started_ = false;
}

Duration LoraHub::cycle() const {
  return std::chrono::milliseconds(pol_.window_ms + static_cast<int>(n_slots_) * pol_.slot_ms);
}

void LoraHub::set_slots(uint8_t n) {
  n_slots_ = std::max<uint8_t>(n, 1);
  if (started_) restart_timer();
}

void LoraHub::restart_timer() {
  timer_ = std::make_unique<PeriodicTimer>(sched_, cycle(), [this] { on_cycle(); });
}

std::unique_ptr<comms::ITransportAdapter> LoraHub::make_adapter(uint8_t sysid, std::string name) {
  return std::make_unique<LoraPeerAdapter>(*this, sysid, std::move(name));
}

LoraHub::Peer& LoraHub::peer(uint8_t sysid) {
  return peers_.try_emplace(sysid, Peer{{}, SeqWindow(std::chrono::duration_cast<Duration>(std::chrono::duration<double>(pol_.resync_s)))})
      .first->second;
}

void LoraHub::attach(uint8_t sysid, RxHandler on_rx) { peer(sysid).on_rx = std::move(on_rx); }

void LoraHub::detach(uint8_t sysid) {
  if (auto it = peers_.find(sysid); it != peers_.end()) it->second.on_rx = nullptr;
  std::erase_if(pending_, [&](const Pending& p) { return p.sysid == sysid; });
}

Status LoraHub::queue(uint8_t sysid, std::span<const uint8_t> body) {
  auto f = decode(body);
  if (!f || !is_gcs_frame(*f) || std::holds_alternative<Beacon>(*f)) {
    return fail(make_error(ErrorCode::kInvalidArgument, "only CMD, GOTO, TASK and TARGET_ACK frames are sent to a vehicle")
                    .with("sysid", std::to_string(sysid)));
  }
  // A retry replaces the queued frame of the same kind: CommandService and MissionDesk re-send until answered.
  std::erase_if(pending_, [&](const Pending& p) { return p.sysid == sysid && same_kind(p.frame, *f); });
  const int sends = std::holds_alternative<Goto>(*f) ? kGotoSends : 1;
  pending_.push_back({sysid, std::move(*f), sched_.now(), sends});
  std::stable_sort(pending_.begin(), pending_.end(), [](const Pending& a, const Pending& b) { return priority(a.frame) < priority(b.frame); });
  return ok();
}

std::optional<LoraHub::Pending> LoraHub::send_queued(Pending p) {
  set_seq(p.frame, ++seq_);
  Peer& pr = peer(p.sysid);
  transmit(p.frame, pr.eui);  // unknown address: broadcast, the frame's target sysid still selects the drone
  ++pr.tx_frames;
  pr.tx_bytes += kMaxSealed;
  if (--p.sends_left <= 0) return std::nullopt;
  p.queued = sched_.now();  // a GOTO waits for its ACK, then goes again in the next window
  return p;
}

void LoraHub::transmit(const Frame& f, std::optional<Eui> dest) {
  auto body = encode(f);
  if (!body) {
    log_->error("lora frame not encodable", {{"error", body.error().describe()}});
    return;
  }
  auto sealed = seal(key_, *body);
  if (!sealed) {
    log_->error("lora frame not sealable", {{"error", sealed.error().describe()}});
    return;
  }
  radio_->send(std::move(*sealed), dest);
}

void LoraHub::on_cycle() {
  if (sched_.now() < mute_until_) return;  // injected fault: the GCS is silent on LoRa
  Beacon b;
  b.seq = ++seq_;
  b.app_ok = true;
  b.slot_ms = static_cast<uint16_t>(pol_.slot_ms);
  b.window_ms = static_cast<uint16_t>(pol_.window_ms);
  b.n_slots = n_slots_;
  transmit(b, std::nullopt);
  ++beacons_;

  // Frames older than two cycles were superseded by their sender's retries or gave up.
  const TimePoint now = sched_.now();
  std::erase_if(pending_, [&](const Pending& p) { return now - p.queued > 2 * cycle(); });
  if (pending_.empty()) return;

  // The same command for every attached vehicle (RTL all, LAND all) goes out once, to everyone.
  if (const auto* front = std::get_if<Command>(&pending_.front().frame)) {
    std::set<uint8_t> attached;
    for (const auto& [id, p] : peers_) {
      if (p.on_rx) attached.insert(id);
    }
    const Cmd first = front->cmd;
    const auto is_first = [first](const Pending& p) {
      const auto* c = std::get_if<Command>(&p.frame);
      return c != nullptr && c->cmd == first;
    };
    std::set<uint8_t> same;
    for (const auto& p : pending_) {
      if (is_first(p)) same.insert(p.sysid);
    }
    if (attached.size() >= 2 && same == attached) {
      Command c = *front;
      c.seq = ++seq_;
      c.target = 0;
      transmit(c, std::nullopt);
      for (uint8_t id : same) ++peer(id).tx_frames;
      std::erase_if(pending_, is_first);
      log_->info("lora command to all", {{"cmd", std::to_string(static_cast<int>(first))}, {"vehicles", std::to_string(same.size())}});
      return;
    }
  }

  // window_ms / slot_ms - 1 frames fit after the beacon (each GCS frame takes about one slot on the air).
  const size_t per_window = static_cast<size_t>(std::max(1, pol_.window_ms / pol_.slot_ms - 1));
  std::vector<Pending> again;
  for (size_t i = 0; i < per_window && !pending_.empty(); ++i) {
    Pending p = std::move(pending_.front());
    pending_.pop_front();
    if (auto r = send_queued(std::move(p))) again.push_back(std::move(*r));
  }
  for (auto& p : again) pending_.push_back(std::move(p));
}

void LoraHub::on_rx(LoraRx rx) {
  auto body = open_sealed(key_, rx.data);
  if (!body) {
    ++rejected_mac_;
    log_->debug("lora frame rejected", {{"error", body.error().describe()}, {"len", std::to_string(rx.data.size())}});
    return;
  }
  auto f = decode(*body);
  if (!f || is_gcs_frame(*f)) {
    ++rejected_mac_;  // authentic but not a drone frame: another GCS on the channel, or a corrupt sender
    return;
  }
  const DroneState s = std::visit(
      [](const auto& x) -> DroneState {
        if constexpr (requires { x.state; }) {
          return x.state;
        } else {
          return {};
        }
      },
      *f);
  auto it = peers_.find(s.sysid);
  if (it == peers_.end() || !it->second.on_rx) {
    if (strangers_[s.sysid]++ == 0) log_->warn("lora frame from a sysid not in the fleet", {{"sysid", std::to_string(s.sysid)}});
    return;
  }
  Peer& p = it->second;
  if (!p.window.accept(s.seq, sched_.now())) {
    ++rejected_replay_;
    log_->warn("lora frame replayed or duplicated", {{"sysid", std::to_string(s.sysid)}, {"seq", std::to_string(s.seq)}});
    return;
  }
  if (const auto* a = std::get_if<Ack>(&*f); a != nullptr && a->cmd == Cmd::kGoto) {
    std::erase_if(pending_, [&](const Pending& q) {
      const auto* g = std::get_if<Goto>(&q.frame);
      return q.sysid == s.sysid && g != nullptr && g->cmd_id == a->cmd_id;
    });
  }
  if (rx.source && p.eui != rx.source) {
    if (p.eui) log_->warn("lora module address changed", {{"sysid", std::to_string(s.sysid)}, {"old", eui_text(*p.eui)}, {"new", eui_text(*rx.source)}});
    p.eui = rx.source;
  }
  ++p.rx_frames;
  p.rx_bytes += rx.data.size();
  if (rx.rssi_dbm) p.rssi_dbm = rx.rssi_dbm;
  if (rx.snr_db) p.snr_db = rx.snr_db;
  comms::RxMeta meta{rx.rssi_dbm, rx.snr_db};
  p.on_rx(*body, comms::TransportAddress{rx.source ? "lora:" + eui_text(*rx.source) : "lora"}, meta);
}

comms::AdapterStatus LoraHub::adapter_status(uint8_t sysid) const {
  comms::AdapterStatus st;
  const auto rs = radio_->status();
  st.health = rs.ok ? comms::AdapterHealth::kOk : comms::AdapterHealth::kFault;
  st.detail = rs.detail;
  st.tx_errors = rs.tx_errors;
  if (auto it = peers_.find(sysid); it != peers_.end()) {
    const Peer& p = it->second;
    st.rx_frames = p.rx_frames;
    st.tx_frames = p.tx_frames;
    st.rx_bytes = p.rx_bytes;
    st.tx_bytes = p.tx_bytes;
    if (p.eui) st.remote = "lora:" + eui_text(*p.eui);
    if (p.rssi_dbm) st.detail += fmt::format(" rssi {:.0f} dBm snr {:.1f} dB", *p.rssi_dbm, p.snr_db.value_or(0.0F));
  }
  return st;
}

nlohmann::json LoraHub::dump() const {
  const auto rs = radio_->status();
  nlohmann::json j = {{"radio_ok", rs.ok}, {"radio", rs.detail}, {"rx_frames", rs.rx_frames}, {"tx_frames", rs.tx_frames},
                      {"tx_errors", rs.tx_errors}, {"beacons", beacons_}, {"slots", n_slots_},
                      {"beacons_muted", sched_.now() < mute_until_},
                      {"cycle_ms", std::chrono::duration_cast<std::chrono::milliseconds>(cycle()).count()},
                      {"rejected_mac", rejected_mac_}, {"rejected_replay", rejected_replay_}, {"queued", pending_.size()}};
  for (const auto& [id, p] : peers_) {
    j["peers"][std::to_string(id)] = {{"eui", p.eui ? eui_text(*p.eui) : ""}, {"rx_frames", p.rx_frames}, {"tx_frames", p.tx_frames},
                                      {"rssi_dbm", p.rssi_dbm ? nlohmann::json(*p.rssi_dbm) : nlohmann::json()},
                                      {"snr_db", p.snr_db ? nlohmann::json(*p.snr_db) : nlohmann::json()}};
  }
  for (const auto& [id, n] : strangers_) j["strangers"][std::to_string(id)] = n;
  return j;
}

}  // namespace rs::lora
