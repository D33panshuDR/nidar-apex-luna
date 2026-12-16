/// @file logger.hpp
/// @brief File logging of device traffic, implemented as a DeviceListener.
///
/// Two size-rotated files are written (dev plan, Module 2):
///  * `tarang_raw_hex.log`  – every byte sent/received/discarded, in hex.
///  * `tarang_app_data.log` – decoded events: RX/TX payloads, ACK/NACK,
///                             link quality and free-form notes.
#pragma once

#include "tarang/device.hpp"

#include <cstddef>
#include <fstream>
#include <mutex>
#include <string>

namespace tarang {

/// Append-only text file that rotates to `<name>.1` when it grows too large.
class RotatingFile {
 public:
  RotatingFile(std::string path, std::size_t max_bytes);
  /// Writes one line prefixed with a local timestamp. Never throws.
  void write_line(const std::string& line) noexcept;
  const std::string& path() const noexcept { return path_; }

 private:
  void open() noexcept;
  void rotate() noexcept;

  std::string path_;
  std::size_t max_bytes_;
  std::size_t written_ = 0;
  std::ofstream stream_;
  std::mutex mutex_;
};

class FileLogger final : public DeviceListener {
 public:
  /// Creates `directory` if needed. @throws std::runtime_error if it cannot be created.
  explicit FileLogger(const std::string& directory, std::size_t max_bytes = 5 * 1024 * 1024);

  /// Free-form application note (configuration changes, user actions...).
  void note(const std::string& message);

  std::string raw_path() const { return raw_.path(); }
  std::string app_path() const { return app_.path(); }

  void on_bytes_sent(const Bytes& bytes) override;
  void on_frame_received(const Frame& frame) override;
  void on_bytes_discarded(const Bytes& bytes) override;
  void on_data_received(const RxPacket& packet) override;
  void on_send_completed(const TxRecord& record) override;
  void on_unsolicited_frame(const Frame& frame) override;
  void on_connection_changed(bool connected, const std::string& reason) override;

 private:
  RotatingFile raw_;
  RotatingFile app_;
};

/// Local wall-clock timestamp "YYYY-MM-DD HH:MM:SS.mmm".
std::string timestamp_now();
/// Local wall-clock time "HH:MM:SS.mmm" of `time`.
std::string clock_time(std::chrono::system_clock::time_point time);

}  // namespace tarang
