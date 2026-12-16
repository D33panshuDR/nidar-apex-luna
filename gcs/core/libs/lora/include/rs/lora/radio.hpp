#pragma once
/// @file radio.hpp
/// @brief The GCS LoRa module (ROOT) behind an interface: Tarang hardware, the UDP simulation for SITL, and fakes.

#include <array>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "rs/common/error.hpp"
#include "rs/common/logger.hpp"
#include "rs/common/scheduler.hpp"

namespace asio {
class io_context;
}

namespace rs::lora {

using Eui = std::array<uint8_t, 8>;

/// One frame heard over the air.
struct LoraRx {
  std::vector<uint8_t> data;
  std::optional<Eui> source;     ///< sender address (the GCS module is a ROOT, so it is known)
  std::optional<float> rssi_dbm; ///< of this frame, when the radio can tell
  std::optional<float> snr_db;
};

struct RadioStatus {
  bool ok{false};        ///< the module answers
  std::string detail;    ///< identity when ok, the last error otherwise
  uint64_t rx_frames{0};
  uint64_t tx_frames{0};
  uint64_t tx_errors{0};
};

/// @brief A LoRa module in the ROOT role.
///
/// Thread-safety: every method is called on the executor thread, and `on_rx` is invoked on it too
/// (implementations with their own threads post through the IScheduler).
class ILoraRadio {
 public:
  using RxHandler = std::function<void(LoraRx)>;
  virtual ~ILoraRadio() = default;
  /// @brief Open the module and start receiving. @return kLinkDown if the module cannot be opened or configured
  virtual Status start(RxHandler on_rx) = 0;
  /// Queue one frame for transmission; never blocks. `dest` empty = broadcast to every drone.
  virtual void send(std::vector<uint8_t> frame, std::optional<Eui> dest) = 0;
  virtual RadioStatus status() const = 0;
  virtual void stop() = 0;
};

/// @brief A TarangConnect-LN module on a serial port, through tarang_core (third_party/tarang).
///
/// start() connects (auto-baud) and applies role ROOT, confirm off and `settings` (written to flash only when they
/// differ). Sends run on a worker thread; after each received frame the worker reads RSSI/SNR, then the frame is
/// posted to the executor. A lost module is reopened on the next send, at most every 2 s.
std::unique_ptr<ILoraRadio> make_tarang_radio(IScheduler& sched, std::string port,
                                              std::map<std::string, std::string> settings, std::shared_ptr<ILogger> log);

/// @brief Simulated air on localhost UDP, shared with rs_air (uav/rs_air/lora/radio.py):
/// node 0 (the GCS) binds 127.0.0.1:`base_port`, the drone with sysid N binds `base_port` + N. A datagram is
/// `<8-byte sender EUI><frame>`; node N's EUI is 52:53:00:00:00:00:00:N. A broadcast goes to every sysid that
/// `peers` returns.
std::unique_ptr<ILoraRadio> make_udp_sim_radio(asio::io_context& io, uint16_t base_port,
                                               std::function<std::vector<uint8_t>()> peers, std::shared_ptr<ILogger> log);

/// Simulated EUI of node `node` (0 = GCS, else the drone's sysid).
Eui sim_eui(uint8_t node);

}  // namespace rs::lora
