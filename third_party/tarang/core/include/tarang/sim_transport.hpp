/// @file sim_transport.hpp
/// @brief In-process emulation of a TarangConnect-LN module behind the Transport interface.
///
/// Implements the documented behaviour (API doc v1.0): AT reads/writes with
/// range validation, volatile vs. flashed parameters, restart, restore
/// defaults, baud-rate switching after restart, data transmission with 0x81
/// status and an optional echoing peer. Used by unit tests, the TUI demo mode
/// (`--simulate`) and for developing integrations without hardware.
#pragma once

#include "tarang/frame.hpp"
#include "tarang/parameters.hpp"
#include "tarang/transport.hpp"

#include <chrono>
#include <condition_variable>
#include <deque>
#include <map>
#include <mutex>
#include <optional>
#include <string>

namespace tarang {

class SimulatedTransport final : public Transport {
 public:
  struct Settings {
    Eui eui = Eui::parse("3C:C1:F6:05:00:00:00:01");
    std::string hardware_version = "SIM-HW-1.0";
    std::string firmware_version = "TarangConnect_LoRaNET_SIM";
    std::string rssi_snr = "-57,9";  // firmware v0_0_9 format "<rssi>,<snr>"
    /// When set, every transmission is echoed back as a 0x80 frame from this peer.
    std::optional<Eui> echo_peer = Eui::parse("3C:C1:F6:05:00:00:00:02");
    /// When true no node acknowledges: like real firmware, a confirmed
    /// unicast then gets no 0x81 at all, and nothing is echoed.
    bool peer_absent = false;
    /// Initial UART rate of the emulated module.
    int module_baud = 9600;
    /// Highest power index accepted by the emulated firmware.
    std::uint8_t max_power_index = 0x16;
  };

  SimulatedTransport() : SimulatedTransport(Settings{}) {}
  explicit SimulatedTransport(Settings settings, int host_baud = 9600);

  void open() override;
  void close() noexcept override;
  bool is_open() const noexcept override;
  void set_baud_rate(int baud_rate) override;
  int baud_rate() const noexcept override;
  void write(const Bytes& bytes) override;
  Bytes read_some(std::chrono::milliseconds timeout) override;
  void flush_input() override;
  std::string name() const override { return "sim://tarang"; }

  /// Pushes bytes to the host as if the module had sent them.
  void inject(const Bytes& bytes);
  /// Makes the next read_some() throw, emulating an unplugged adapter.
  void fail_link();
  /// Current (volatile) value of a configuration parameter in the module.
  std::uint32_t module_value(CommandId id) const;
  /// Value stored in emulated flash.
  std::uint32_t flashed_value(CommandId id) const;
  /// Every frame the host has written, for assertions.
  std::vector<Bytes> written_frames() const;
  void set_peer_absent(bool absent);

 private:
  void handle(const Frame& frame);
  void handle_at(const Frame& frame);
  void reply(const Bytes& bytes);
  void reply_at(CommandId id, AtStatus status, const Bytes& value = {});
  void boot();

  mutable std::mutex mutex_;
  std::condition_variable cv_;
  Settings settings_;
  int host_baud_;
  int module_baud_;
  bool open_ = false;
  bool fail_ = false;
  std::deque<std::uint8_t> to_host_;
  FrameParser from_host_;
  std::vector<Bytes> written_;
  std::map<CommandId, std::uint32_t> volatile_;
  std::map<CommandId, std::uint32_t> flash_;
};

}  // namespace tarang
