/// @file bytes.hpp
/// @brief Byte buffers, hex formatting/parsing and the 64-bit EUI address type.
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace tarang {

/// Raw byte buffer used throughout the library.
using Bytes = std::vector<std::uint8_t>;

/// Formats bytes as upper-case hex pairs, e.g. `2B 05 02`.
/// @param separator Character placed between pairs; '\0' for none.
std::string to_hex(const Bytes& bytes, char separator = ' ');

/// Formats a single byte as two upper-case hex digits.
std::string to_hex(std::uint8_t byte);

/// Parses a hex string into bytes.
///
/// Accepts optional `0x` prefixes and any of ` `, `:`, `-`, `,` as separators,
/// e.g. `"2B 05 02"`, `"2b:05:02"`, `"2B0502"`.
/// @throws std::invalid_argument on non-hex characters or an odd digit count.
Bytes parse_hex(std::string_view text);

/// Renders bytes as printable ASCII, replacing non-printable bytes with '.'.
std::string to_printable(const Bytes& bytes);

/// True when every byte is printable ASCII (or tab/CR/LF).
bool is_printable(const Bytes& bytes);

/// 64-bit Extended Unique Identifier (the module's MAC address).
class Eui {
 public:
  static constexpr std::size_t kSize = 8;

  Eui() = default;
  explicit Eui(const std::array<std::uint8_t, kSize>& bytes) : bytes_(bytes) {}

  /// Builds an EUI from exactly eight bytes.
  /// @throws std::invalid_argument if the size is not eight.
  static Eui from_bytes(const Bytes& bytes);

  /// Parses `3C:C1:F6:05:00:00:00:02`, `3CC1F60500000002`, etc.
  /// @throws std::invalid_argument if the text is not eight hex bytes.
  static Eui parse(std::string_view text);

  /// The broadcast address FF:FF:FF:FF:FF:FF:FF:FF.
  static Eui broadcast();

  const std::array<std::uint8_t, kSize>& bytes() const noexcept { return bytes_; }
  Bytes to_bytes() const { return Bytes(bytes_.begin(), bytes_.end()); }

  /// Colon separated upper-case form, e.g. `3C:C1:F6:05:00:00:00:02`.
  std::string to_string() const;

  bool is_broadcast() const noexcept;

  friend bool operator==(const Eui& a, const Eui& b) noexcept { return a.bytes_ == b.bytes_; }
  friend bool operator!=(const Eui& a, const Eui& b) noexcept { return !(a == b); }

 private:
  std::array<std::uint8_t, kSize> bytes_{};
};

}  // namespace tarang
