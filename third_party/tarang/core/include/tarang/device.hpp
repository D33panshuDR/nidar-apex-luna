/// @file device.hpp
/// @brief High-level, thread-safe driver for one TarangConnect-LN module.
///
/// Architecture
/// ------------
///  * A background reader thread continuously drains the Transport and feeds a
///    FrameParser, so unsolicited over-the-air data is never lost and never
///    confused with command responses.
///  * Request/response calls (AT commands, data transmissions) are serialised:
///    the module serves exactly one API at a time (API doc §4.5). The caller
///    blocks until the matching response arrives or the timeout expires.
///  * Everything observable (raw bytes, received data, unsolicited frames,
///    connection changes) is published to DeviceListener observers. Listeners
///    are invoked on the reader thread and must not block for long.
///
/// The class has no UI dependency; the TUI, the CLI and the ROS 2 bridge are
/// all thin layers over it.
#pragma once

#include "tarang/bytes.hpp"
#include "tarang/frame.hpp"
#include "tarang/parameters.hpp"
#include "tarang/protocol.hpp"
#include "tarang/radio.hpp"
#include "tarang/transport.hpp"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace tarang {

/// Application data received over the air (packet types 0x80 / 0x83).
///
/// Frame layout depends on the receiving module's role (verified on firmware
/// v0_0_9): a ROOT gets `2D len 80 00 <source EUI> <data>`, a SLAVE gets
/// `2D len 80 00 <data>` without the sender's address.
struct RxPacket {
  std::optional<Eui> source;  ///< Sender address (ROOT receivers only).
  Bytes data;
  bool multicast = false;
  std::uint8_t flags = 0;  ///< Byte following the packet type (documented as 0x00).
  std::chrono::system_clock::time_point time;
};

/// Outcome of a data transmission.
///
/// Sent-status (0x81) semantics observed on firmware v0_0_9 with two modules:
///  * success is reported as `81 07` (the document says `81 00`), both for a
///    local transmission (Confirm off) and for an acknowledged one (Confirm on);
///  * a confirmed unicast that is not acknowledged produces *no* 0x81 at all,
///    so a Timeout means "not delivered";
///  * a broadcast with Confirm on produces no 0x81 either.
struct SendResult {
  enum class Outcome {
    Ack,      ///< 0x81 success: delivered (Confirm on) or transmitted (Confirm off).
    Nack,     ///< 0x81 failure status (documented 0x01, or any unknown code).
    Timeout,  ///< No 0x81 within the timeout (with Confirm on: not acknowledged).
    Sent,     ///< Written without waiting for a status (confirmed broadcast).
  };
  Outcome outcome = Outcome::Timeout;
  std::optional<std::uint8_t> status_code;  ///< Raw 0x81 status byte, if one arrived.
  std::chrono::milliseconds latency{0};     ///< From UART write to 0x81 status.

  bool ok() const noexcept { return outcome == Outcome::Ack || outcome == Outcome::Sent; }
};

/// Maps a 0x81 status byte to an outcome: 0x00 (documented) and 0x07
/// (observed) are success, everything else is a failure.
SendResult::Outcome interpret_send_status(std::uint8_t code) noexcept;

/// Whether the module will report a 0x81 status for this transmission
/// (it does not for broadcasts while Confirm Message is enabled).
bool expects_send_status(bool confirm_enabled, const std::optional<Eui>& destination) noexcept;

/// Per-transmission options.
struct SendOptions {
  std::chrono::milliseconds timeout{3000};  ///< Max wait for the 0x81 status.
  bool wait_for_status = true;              ///< False: return right after writing (outcome Sent).
};

std::string to_string(SendResult::Outcome outcome);

/// A completed transmission, as reported to listeners.
struct TxRecord {
  std::optional<Eui> destination;  ///< Set for ROOT (0x05) transmissions.
  Bytes payload;
  SendResult result;
  std::chrono::system_clock::time_point time;
};

/// Observer of device activity. Default implementations ignore the event.
/// All callbacks except on_send_completed run on the reader thread.
class DeviceListener {
 public:
  virtual ~DeviceListener() = default;
  /// Exact bytes written to the module.
  virtual void on_bytes_sent(const Bytes& /*bytes*/) {}
  /// Every well-formed frame received (before dispatching).
  virtual void on_frame_received(const Frame& /*frame*/) {}
  /// Bytes dropped while resynchronising (noise, boot messages, truncated frames).
  virtual void on_bytes_discarded(const Bytes& /*bytes*/) {}
  /// Application data received over the air.
  virtual void on_data_received(const RxPacket& /*packet*/) {}
  /// A transmission finished (runs on the thread that called send()).
  virtual void on_send_completed(const TxRecord& /*record*/) {}
  /// A frame that matched no pending request (late response, stray 0x81, ...).
  virtual void on_unsolicited_frame(const Frame& /*frame*/) {}
  virtual void on_connection_changed(bool /*connected*/, const std::string& /*reason*/) {}
  /// The module announced that it (re)booted ("TarangNetStart" banner).
  virtual void on_module_started() {}
};

/// Timing knobs. Defaults follow the API document's recommendations.
struct DeviceOptions {
  std::chrono::milliseconds response_timeout{1000};  ///< AT responses (doc: >= 500 ms).
  std::chrono::milliseconds probe_timeout{600};      ///< Per-baud probe while auto-detecting.
  std::chrono::milliseconds restore_timeout{3500};   ///< Restore Defaults (doc: up to 2 s).
  std::chrono::milliseconds restart_delay{2000};     ///< Max boot wait after Restart (doc: 2 s).
  std::chrono::milliseconds boot_settle{150};        ///< Extra wait after the boot banner.
  std::chrono::milliseconds read_poll{20};           ///< Reader thread poll interval.
};

/// Result of TarangDevice::apply().
struct ApplyResult {
  std::vector<CommandId> written;     ///< Parameters written, in order.
  ModuleConfig verified;              ///< Configuration read back after restart.
  std::vector<CommandId> mismatched;  ///< Parameters whose read-back differs.
  int host_baud_rate = 0;             ///< UART rate in use afterwards.

  bool ok() const noexcept { return mismatched.empty(); }
};

/// Progress messages for long sequences ("Writing Data rate...").
using ProgressCallback = std::function<void(const std::string&)>;

/// A conservative 0x81 wait time for a payload: time-on-air (twice when
/// Confirm Message is enabled, for the over-the-air ACK) plus margin.
std::chrono::milliseconds recommended_send_timeout(const DataRate& rate, std::size_t payload_bytes,
                                                   bool confirm_enabled);

class TarangDevice {
 public:
  explicit TarangDevice(std::unique_ptr<Transport> transport, DeviceOptions options = {});
  ~TarangDevice();

  TarangDevice(const TarangDevice&) = delete;
  TarangDevice& operator=(const TarangDevice&) = delete;

  // --- Observers ----------------------------------------------------------
  void add_listener(std::shared_ptr<DeviceListener> listener);
  void remove_listener(const std::shared_ptr<DeviceListener>& listener);

  // --- Connection -----------------------------------------------------------
  /// Opens the port, starts the reader and verifies the module answers by
  /// reading its firmware version. With `auto_baud`, every supported UART
  /// rate is tried (current one first).
  /// @return the UART rate the module answered at.
  /// @throws TransportError if the port cannot be opened, TimeoutError if the
  ///         module never answers.
  int connect(bool auto_baud = true);
  void disconnect() noexcept;
  bool is_connected() const noexcept { return connected_.load(); }
  /// Role last read from the module (decides how RX frames are decoded).
  std::optional<Role> role() const noexcept;
  std::string port_name() const { return transport_->name(); }
  int baud_rate() const noexcept { return transport_->baud_rate(); }
  const DeviceOptions& options() const noexcept { return options_; }

  // --- AT command layer -------------------------------------------------------
  /// Reads a parameter's raw value bytes. @throws CommandRejected, TimeoutError, ProtocolError.
  Bytes read_raw(CommandId id);
  /// Writes raw value bytes (R/W selector 0x01).
  void write_raw(CommandId id, const Bytes& value);

  /// Reads and decodes an integer parameter.
  std::uint32_t read_value(CommandId id);
  /// Validates, encodes and writes an integer parameter (volatile until flash_write()).
  void write_value(CommandId id, std::uint32_t value);

  DeviceInfo read_info();
  /// Reads every configuration parameter. Undocumented values are kept as-is.
  ModuleConfig read_config();
  LinkQuality read_link_quality();

  /// Saves the current parameters to non-volatile memory (00 02).
  void flash_write();
  /// Reboots the module (00 01) and waits for its boot banner (at most
  /// `restart_delay`, after which it is assumed to be up).
  void restart();
  /// Restores factory defaults (00 00) — volatile until flash_write() + restart().
  void restore_defaults();
  /// restore_defaults() + flash_write() + restart(), then re-detects the
  /// UART rate (the factory default is 9600).
  ModuleConfig factory_reset(const ProgressCallback& progress = {});

  /// Writes every parameter of `desired` that differs from `current`, then
  /// runs Flash Write -> Restart -> read-back verification, switching the
  /// host UART if the baud rate changed. Does nothing if nothing changed.
  ApplyResult apply(const ModuleConfig& desired, const ModuleConfig& current,
                    const ProgressCallback& progress = {});

  // --- Data layer -----------------------------------------------------------------
  /// Transmits `payload`. Without destination a SLAVE frame (0x04) is sent;
  /// with a destination a ROOT frame (0x05) addressed to it. Blocks until the
  /// module reports the 0x81 status or `timeout` expires.
  /// @throws std::invalid_argument for empty/oversized payloads.
  SendResult send(const Bytes& payload, const std::optional<Eui>& destination, const SendOptions& options);
  SendResult send(const Bytes& payload, const std::optional<Eui>& destination, std::chrono::milliseconds timeout) {
    return send(payload, destination, SendOptions{timeout, true});
  }

  /// Largest payload accepted by send() for the given addressing mode.
  static std::size_t max_payload(bool root) noexcept;

  /// Writes arbitrary bytes without waiting for a reply (protocol debugging).
  void send_raw(const Bytes& bytes);

 private:
  struct Pending {
    PacketType expect;
    std::optional<CommandId> command;
    std::optional<Frame> reply;
  };

  Frame request(const Bytes& frame, PacketType expect, std::optional<CommandId> command,
                std::chrono::milliseconds timeout);
  Frame at_request(AtAccess access, CommandId id, const Bytes& value, std::chrono::milliseconds timeout);
  void expect_success(const Frame& reply, CommandId id) const;
  void system_command(CommandId id, std::chrono::milliseconds timeout);
  bool probe(std::chrono::milliseconds timeout);
  int detect_baud(const std::vector<int>& candidates);
  void switch_host_baud(int baud_rate);

  void start_reader();
  void stop_reader() noexcept;
  void reader_loop();
  void dispatch(const Frame& frame);
  void handle_link_failure(const std::string& reason);
  void write_bytes(const Bytes& bytes);

  template <typename Fn>
  void notify(Fn&& fn);

  std::unique_ptr<Transport> transport_;
  DeviceOptions options_;
  FrameParser parser_;

  std::recursive_mutex api_mutex_;  ///< One API in flight at a time.

  std::mutex pending_mutex_;
  std::condition_variable pending_cv_;
  Pending* pending_ = nullptr;
  bool link_failed_ = false;
  std::uint64_t boot_count_ = 0;  ///< Boot banners seen (guarded by pending_mutex_).

  std::mutex listeners_mutex_;
  std::vector<std::shared_ptr<DeviceListener>> listeners_;

  std::thread reader_;
  std::atomic<bool> stop_reader_{false};
  std::atomic<bool> connected_{false};
  std::atomic<int> role_{-1};  ///< -1 unknown, otherwise Role value; updated on every role read.
};

}  // namespace tarang
