#pragma once
// Strong types shared by all modules (doc 02 §2): a sysid can't be passed where a slot is expected.

#include <compare>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <string_view>

namespace rs {

struct VehicleId {
  uint8_t sysid{0};
  auto operator<=>(const VehicleId&) const = default;
};

struct CommandId {
  std::string value;
  auto operator<=>(const CommandId&) const = default;
  bool empty() const { return value.empty(); }
};

enum class VehicleRole : uint8_t { kScout, kDelivery };
std::string_view to_string(VehicleRole role);
std::optional<VehicleRole> parse_role(std::string_view s);

// Generates time-sortable unique ids ("c-<ms-hex>-<counter-hex>-<random>"); thread-safe.
std::string new_id(std::string_view prefix);

}  // namespace rs

template <>
struct std::hash<rs::VehicleId> {
  size_t operator()(const rs::VehicleId& v) const noexcept { return v.sysid; }
};
