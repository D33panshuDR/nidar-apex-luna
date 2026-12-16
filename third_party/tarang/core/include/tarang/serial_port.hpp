/// @file serial_port.hpp
/// @brief POSIX (Linux/macOS) UART implementation of Transport: raw 8N1, no flow control.
#pragma once

#include "tarang/transport.hpp"

#include <string>
#include <vector>

namespace tarang {

class SerialPort final : public Transport {
 public:
  /// @throws std::invalid_argument for an empty path or unsupported baud rate.
  explicit SerialPort(std::string path, int baud_rate = 9600);
  ~SerialPort() override;

  SerialPort(const SerialPort&) = delete;
  SerialPort& operator=(const SerialPort&) = delete;

  void open() override;
  void close() noexcept override;
  bool is_open() const noexcept override { return fd_ >= 0; }
  void set_baud_rate(int baud_rate) override;
  int baud_rate() const noexcept override { return baud_rate_; }
  void write(const Bytes& bytes) override;
  Bytes read_some(std::chrono::milliseconds timeout) override;
  void flush_input() override;
  std::string name() const override { return path_; }

  /// Lists likely serial devices (/dev/ttyUSB*, /dev/ttyACM*, /dev/serial/by-id/*).
  static std::vector<std::string> list_ports();

 private:
  void configure();

  std::string path_;
  int baud_rate_;
  int fd_ = -1;
};

}  // namespace tarang
