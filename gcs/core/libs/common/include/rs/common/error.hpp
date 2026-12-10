#pragma once
// Error model (architecture_v2 doc 02 §5.1): no exceptions across module boundaries; fallible
// functions return Result<T>. ErrorCode values match rs.v1.ErrorCode in proto/rs/v1/common.proto.

#include <expected>
#include <map>
#include <memory>
#include <source_location>
#include <string>
#include <string_view>

namespace rs {

enum class ErrorCode : int {
  kUnspecified = 0,
  kTimeout = 1,
  kDenied = 2,
  kRejectedByPolicy = 3,
  kOutsideFence = 4,
  kVehicleUnavailable = 5,
  kLinkDown = 6,
  kInvalidArgument = 7,
  kNotImplemented = 8,
  kServiceUnavailable = 9,
  kInternal = 10,
  kNoRoute = 11,
  kQueueFull = 12,
  kCancelled = 13,
  kConflict = 14,
  kFailed = 15,
  kNotFound = 16,
  kConfig = 17,
};

std::string_view to_string(ErrorCode code);

struct Error {
  ErrorCode code{ErrorCode::kInternal};
  std::string message;
  std::map<std::string, std::string> context;
  std::shared_ptr<const Error> cause;
  std::source_location where = std::source_location::current();

  // Adds a context entry; usable on temporaries: make_error(...).with("vehicle", "D1").
  Error with(std::string key, std::string value) &&;
  Error caused_by(Error inner) &&;
  // One line: "TIMEOUT: no COMMAND_ACK [vehicle=D1 cmd=400] (at command_service.cpp:120) <- cause..."
  std::string describe() const;
};

template <class T>
using Result = std::expected<T, Error>;
using Status = std::expected<void, Error>;

Error make_error(ErrorCode code, std::string message,
                 std::source_location where = std::source_location::current());

inline std::unexpected<Error> fail(ErrorCode code, std::string message,
                                   std::source_location where = std::source_location::current()) {
  return std::unexpected<Error>(make_error(code, std::move(message), where));
}
inline std::unexpected<Error> fail(Error e) { return std::unexpected<Error>(std::move(e)); }

inline Status ok() { return {}; }

}  // namespace rs
