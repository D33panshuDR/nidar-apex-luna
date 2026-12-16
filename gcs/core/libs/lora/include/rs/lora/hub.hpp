#pragma once
/// @file hub.hpp
/// @brief The GCS end of the LoRa backup link: one radio (ROOT) shared by every vehicle (ADR 0005).
///
/// Star topology with a GCS-led cycle:
///
///     | BEACON + queued GCS frames (window_ms) | slot 0 | slot 1 | ... | slot n-1 |   then the next BEACON
///
/// Queued GCS frames go out by priority: safety commands and task aborts, then GOTO and TASK, then TARGET_ACK.
/// A newer frame of the same kind for the same vehicle replaces the queued one (the senders retry). A GOTO,
/// which nobody upstream retries, is sent up to three times until the drone ACKs it.
///
/// The hub owns the radio and the cycle. Each vehicle gets a LoraPeerAdapter (Transport::kLora) that the
/// CommsGateway uses like any other binding: its sends are queued for the next GCS window, and frames from that
/// vehicle's sysid are handed to it. The hub checks every received frame's MAC and replay window before any
/// adapter sees it, and learns each drone's module address (EUI) from its first valid frame.

#include <deque>
#include <map>
#include <memory>
#include <span>

#include <nlohmann/json.hpp>

#include "rs/common/config.hpp"
#include "rs/comms/adapter.hpp"
#include "rs/lora/frames.hpp"
#include "rs/lora/radio.hpp"

namespace rs::lora {

class LoraHub {
 public:
  /// @param radio the GCS module; started by start()
  /// @param key the shared link key (RS_LORA_KEY)
  /// @param pol timings; must outlive the hub
  LoraHub(IScheduler& sched, std::unique_ptr<ILoraRadio> radio, Key key, const LoraPolicy& pol, std::shared_ptr<ILogger> log);
  ~LoraHub();
  LoraHub(const LoraHub&) = delete;
  LoraHub& operator=(const LoraHub&) = delete;

  /// @brief Start the radio and the beacon cycle. @return the radio's error if it cannot start
  Status start();
  void stop();

  /// @brief A transport adapter for one vehicle. The hub must outlive it. Executor thread only.
  std::unique_ptr<comms::ITransportAdapter> make_adapter(uint8_t sysid, std::string name);
  /// Number of drone slots announced in each beacon (the cycle is window_ms + n * slot_ms long).
  void set_slots(uint8_t n);
  uint8_t slots() const { return n_slots_; }
  Duration cycle() const;
  /// Runs one cycle: beacon, then the queued commands. Driven by an internal timer; public for tests.
  void on_cycle();
  nlohmann::json dump() const;
  /// @brief Fault injection: send no beacon before `until` (a past time ends it). Beacons are broadcast, so this
  /// silences the GCS for every drone; without beacons the drones stop transmitting and relaying the GCS heartbeat.
  void mute_beacons_until(TimePoint until) { mute_until_ = until; }

  // Used by LoraPeerAdapter.
  using RxHandler = comms::ITransportAdapter::FrameHandler;
  void attach(uint8_t sysid, RxHandler on_rx);
  void detach(uint8_t sysid);
  /// @brief Queue a GCS frame body (from LoraCodec) for the next window.
  /// @return kInvalidArgument if it is not a CMD, GOTO, TASK or TARGET_ACK frame
  Status queue(uint8_t sysid, std::span<const uint8_t> body);
  comms::AdapterStatus adapter_status(uint8_t sysid) const;

 private:
  struct Peer {
    RxHandler on_rx;
    SeqWindow window;
    std::optional<Eui> eui;
    std::optional<float> rssi_dbm;
    std::optional<float> snr_db;
    uint64_t rx_frames{0};
    uint64_t tx_frames{0};
    uint64_t rx_bytes{0};
    uint64_t tx_bytes{0};
  };
  struct Pending {
    uint8_t sysid;
    Frame frame;  ///< a GCS frame: Command, Goto, Task or TargetAck
    TimePoint queued;
    int sends_left{1};
  };

  void on_rx(LoraRx rx);
  /// Sends one queued frame; returns it if it is to go again in a later window (an unacknowledged GOTO).
  std::optional<Pending> send_queued(Pending p);
  void transmit(const Frame& f, std::optional<Eui> dest);
  Peer& peer(uint8_t sysid);
  void restart_timer();

  IScheduler& sched_;
  std::unique_ptr<ILoraRadio> radio_;
  Key key_;
  const LoraPolicy& pol_;
  std::shared_ptr<ILogger> log_;
  std::map<uint8_t, Peer> peers_;
  std::deque<Pending> pending_;
  std::map<uint8_t, uint64_t> strangers_;  // frames from sysids no vehicle is attached for
  uint8_t seq_{0};
  uint8_t n_slots_{1};
  uint64_t rejected_mac_{0};
  uint64_t rejected_replay_{0};
  uint64_t beacons_{0};
  TimePoint mute_until_{};
  bool started_{false};
  std::unique_ptr<PeriodicTimer> timer_;
  std::shared_ptr<bool> alive_ = std::make_shared<bool>(true);
};

}  // namespace rs::lora
