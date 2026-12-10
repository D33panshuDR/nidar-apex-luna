#include "rs/common/types.hpp"

#include <atomic>
#include <chrono>
#include <random>

#include <fmt/format.h>

namespace rs {

std::string_view to_string(VehicleRole role) {
  switch (role) {
    case VehicleRole::kScout: return "scout";
    case VehicleRole::kDelivery: return "delivery";
  }
  return "unknown";
}

std::optional<VehicleRole> parse_role(std::string_view s) {
  if (s == "scout") return VehicleRole::kScout;
  if (s == "delivery") return VehicleRole::kDelivery;
  return std::nullopt;
}

std::string new_id(std::string_view prefix) {
  static std::atomic<uint32_t> counter{0};
  static const uint32_t salt = std::random_device{}();
  const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                      std::chrono::system_clock::now().time_since_epoch())
                      .count();
  const uint32_t n = counter.fetch_add(1, std::memory_order_relaxed);
  return fmt::format("{}-{:x}-{:x}-{:04x}", prefix, ms, n, salt & 0xffffU);
}

}  // namespace rs
