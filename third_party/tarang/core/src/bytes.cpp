#include "tarang/bytes.hpp"

#include <cctype>
#include <stdexcept>

namespace tarang {
namespace {

constexpr char kDigits[] = "0123456789ABCDEF";

int hex_value(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

bool is_separator(char c) { return c == ' ' || c == ':' || c == '-' || c == ',' || c == '\t'; }

}  // namespace

std::string to_hex(std::uint8_t byte) {
  return {kDigits[byte >> 4], kDigits[byte & 0x0F]};
}

std::string to_hex(const Bytes& bytes, char separator) {
  std::string out;
  out.reserve(bytes.size() * 3);
  for (std::size_t i = 0; i < bytes.size(); ++i) {
    if (i != 0 && separator != '\0') out.push_back(separator);
    out += to_hex(bytes[i]);
  }
  return out;
}

Bytes parse_hex(std::string_view text) {
  // Split on separators. With separators every token is one byte (1-2 digits);
  // without separators the digits are consumed in pairs.
  std::vector<std::string_view> tokens;
  std::size_t begin = 0;
  bool separated = false;
  for (std::size_t i = 0; i <= text.size(); ++i) {
    if (i == text.size() || is_separator(text[i])) {
      if (i < text.size()) separated = true;
      if (i > begin) tokens.push_back(text.substr(begin, i - begin));
      begin = i + 1;
    }
  }

  Bytes out;
  for (auto token : tokens) {
    if (token.size() >= 2 && token[0] == '0' && (token[1] == 'x' || token[1] == 'X')) {
      token.remove_prefix(2);
    }
    if (token.empty()) throw std::invalid_argument("empty hex token");
    for (const char c : token) {
      if (hex_value(c) < 0) {
        throw std::invalid_argument(std::string("invalid hex character '") + c + "'");
      }
    }
    if (separated) {
      if (token.size() > 2) {
        throw std::invalid_argument("hex token '" + std::string(token) + "' is longer than one byte");
      }
      out.push_back(static_cast<std::uint8_t>(
          token.size() == 1 ? hex_value(token[0]) : hex_value(token[0]) << 4 | hex_value(token[1])));
      continue;
    }
    if (token.size() % 2 != 0) throw std::invalid_argument("hex string has an odd number of digits");
    for (std::size_t i = 0; i < token.size(); i += 2) {
      out.push_back(static_cast<std::uint8_t>(hex_value(token[i]) << 4 | hex_value(token[i + 1])));
    }
  }
  return out;
}

std::string to_printable(const Bytes& bytes) {
  std::string out;
  out.reserve(bytes.size());
  for (const auto b : bytes) {
    out.push_back(std::isprint(b) ? static_cast<char>(b) : '.');
  }
  return out;
}

bool is_printable(const Bytes& bytes) {
  for (const auto b : bytes) {
    if (!std::isprint(b) && b != '\t' && b != '\r' && b != '\n') return false;
  }
  return true;
}

Eui Eui::from_bytes(const Bytes& bytes) {
  if (bytes.size() != kSize) {
    throw std::invalid_argument("EUI must be exactly 8 bytes, got " + std::to_string(bytes.size()));
  }
  std::array<std::uint8_t, kSize> raw{};
  for (std::size_t i = 0; i < kSize; ++i) raw[i] = bytes[i];
  return Eui(raw);
}

Eui Eui::parse(std::string_view text) {
  Bytes bytes;
  try {
    bytes = parse_hex(text);
  } catch (const std::invalid_argument& e) {
    throw std::invalid_argument(std::string("invalid EUI: ") + e.what());
  }
  if (bytes.size() != kSize) {
    throw std::invalid_argument("EUI must contain eight hex bytes (e.g. 3C:C1:F6:05:00:00:00:02)");
  }
  return from_bytes(bytes);
}

Eui Eui::broadcast() {
  std::array<std::uint8_t, kSize> raw{};
  raw.fill(0xFF);
  return Eui(raw);
}

std::string Eui::to_string() const { return to_hex(to_bytes(), ':'); }

bool Eui::is_broadcast() const noexcept {
  for (const auto b : bytes_) {
    if (b != 0xFF) return false;
  }
  return true;
}

}  // namespace tarang
