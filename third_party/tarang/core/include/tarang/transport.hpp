/// @file transport.hpp
/// @brief Abstract byte transport between the host and a module.
///
/// TarangDevice only depends on this interface (dependency inversion), so it
/// can run over a POSIX serial port, a TCP serial bridge, or the scripted mock
/// transport used by the unit tests.
#pragma once

#include "tarang/bytes.hpp"

#include <chrono>
#include <string>

namespace tarang {

class Transport {
 public:
  virtual ~Transport() = default;

  /// Opens the link. Calling open() on an open transport is a no-op.
  /// @throws TransportError on failure.
  virtual void open() = 0;
  virtual void close() noexcept = 0;
  virtual bool is_open() const noexcept = 0;

  /// Changes the line rate; re-applies it immediately when open.
  /// @throws std::invalid_argument for unsupported rates, TransportError on I/O failure.
  virtual void set_baud_rate(int baud_rate) = 0;
  virtual int baud_rate() const noexcept = 0;

  /// Writes all bytes as one burst (no inter-character gaps). @throws TransportError.
  virtual void write(const Bytes& bytes) = 0;

  /// Returns whatever bytes arrive within `timeout` (possibly none).
  /// @throws TransportError when the link fails (e.g. adapter unplugged).
  virtual Bytes read_some(std::chrono::milliseconds timeout) = 0;

  /// Discards unread input buffered by the OS.
  virtual void flush_input() = 0;

  /// Human readable endpoint, e.g. "/dev/ttyUSB0".
  virtual std::string name() const = 0;
};

}  // namespace tarang
