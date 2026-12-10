#include "rs/common/error.hpp"

#include <filesystem>

#include <fmt/format.h>

namespace rs {

std::string_view to_string(ErrorCode code) {
  switch (code) {
    case ErrorCode::kUnspecified: return "UNSPECIFIED";
    case ErrorCode::kTimeout: return "TIMEOUT";
    case ErrorCode::kDenied: return "DENIED";
    case ErrorCode::kRejectedByPolicy: return "REJECTED_BY_POLICY";
    case ErrorCode::kOutsideFence: return "OUTSIDE_FENCE";
    case ErrorCode::kVehicleUnavailable: return "VEHICLE_UNAVAILABLE";
    case ErrorCode::kLinkDown: return "LINK_DOWN";
    case ErrorCode::kInvalidArgument: return "INVALID_ARGUMENT";
    case ErrorCode::kNotImplemented: return "NOT_IMPLEMENTED";
    case ErrorCode::kServiceUnavailable: return "SERVICE_UNAVAILABLE";
    case ErrorCode::kInternal: return "INTERNAL";
    case ErrorCode::kNoRoute: return "NO_ROUTE";
    case ErrorCode::kQueueFull: return "QUEUE_FULL";
    case ErrorCode::kCancelled: return "CANCELLED";
    case ErrorCode::kConflict: return "CONFLICT";
    case ErrorCode::kFailed: return "FAILED";
    case ErrorCode::kNotFound: return "NOT_FOUND";
    case ErrorCode::kConfig: return "CONFIG";
  }
  return "UNKNOWN";
}

Error Error::with(std::string key, std::string value) && {
  context[std::move(key)] = std::move(value);
  return std::move(*this);
}

Error Error::caused_by(Error inner) && {
  cause = std::make_shared<const Error>(std::move(inner));
  return std::move(*this);
}

std::string Error::describe() const {
  std::string ctx;
  for (const auto& [k, v] : context) {
    ctx += fmt::format("{}{}={}", ctx.empty() ? "" : " ", k, v);
  }
  std::string out = fmt::format("{}: {}", to_string(code), message);
  if (!ctx.empty()) out += fmt::format(" [{}]", ctx);
  out += fmt::format(" (at {}:{})", std::filesystem::path(where.file_name()).filename().string(), where.line());
  if (cause) out += " <- " + cause->describe();
  return out;
}

Error make_error(ErrorCode code, std::string message, std::source_location where) {
  Error e;
  e.code = code;
  e.message = std::move(message);
  e.where = where;
  return e;
}

}  // namespace rs
