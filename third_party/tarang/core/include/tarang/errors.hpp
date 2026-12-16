/// @file errors.hpp
/// @brief Exception hierarchy used by tarang_core.
///
/// Every error thrown by the library derives from tarang::Error, so callers may
/// catch the base type or a specific subtype to react differently (e.g. retry
/// on TimeoutError, show validation feedback on CommandRejected).
#pragma once

#include "tarang/protocol.hpp"

#include <stdexcept>
#include <string>

namespace tarang {

/// Base class of all tarang_core errors.
class Error : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

/// The serial port could not be opened, configured, read or written.
class TransportError : public Error {
 public:
  using Error::Error;
};

/// The module did not answer within the allotted time.
class TimeoutError : public Error {
 public:
  using Error::Error;
};

/// The module answered with bytes that violate the documented protocol.
class ProtocolError : public Error {
 public:
  using Error::Error;
};

/// The module answered an AT command with a non-success execution status.
class CommandRejected : public Error {
 public:
  CommandRejected(CommandId command, AtStatus status)
      : Error("module rejected command " + command_label(command) + ": " + to_string(status)),
        command_(command),
        status_(status) {}

  CommandId command() const noexcept { return command_; }
  AtStatus status() const noexcept { return status_; }

 private:
  CommandId command_;
  AtStatus status_;
};

}  // namespace tarang
