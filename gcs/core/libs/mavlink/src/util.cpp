// MAVLINK_USE_MESSAGE_INFO pulls in the name tables; only this translation unit needs them.
#define MAVLINK_USE_MESSAGE_INFO
#include "rs/mavlink/util.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <charconv>
#include <cmath>
#include <cstring>
#include <utility>

#include <fmt/format.h>

#include "rs_mav_cmd_names.hpp"

namespace rs::mav {

std::string msg_name(uint32_t msgid) {
  const mavlink_message_info_t* info = mavlink_get_message_info_by_id(msgid);
  return info ? std::string(info->name) : fmt::format("MSG_{}", msgid);
}

std::optional<uint32_t> msg_id(std::string_view name) {
  const std::string n(name);
  const mavlink_message_info_t* info = mavlink_get_message_info_by_name(n.c_str());
  if (!info) return std::nullopt;
  return info->msgid;
}

std::string command_name(uint32_t command) {
  switch (command) {
    case MAV_CMD_COMPONENT_ARM_DISARM: return "ARM_DISARM";
    case MAV_CMD_DO_SET_MODE: return "DO_SET_MODE";
    case MAV_CMD_NAV_TAKEOFF: return "NAV_TAKEOFF";
    case MAV_CMD_NAV_LAND: return "NAV_LAND";
    case MAV_CMD_NAV_RETURN_TO_LAUNCH: return "NAV_RTL";
    case MAV_CMD_DO_SET_SERVO: return "DO_SET_SERVO";
    case MAV_CMD_SET_MESSAGE_INTERVAL: return "SET_MESSAGE_INTERVAL";
    case MAV_CMD_REQUEST_MESSAGE: return "REQUEST_MESSAGE";
    case MAV_CMD_DO_REPOSITION: return "DO_REPOSITION";
    default: return fmt::format("CMD_{}", command);
  }
}

std::string_view result_name(uint8_t r) {
  switch (r) {
    case MAV_RESULT_ACCEPTED: return "ACCEPTED";
    case MAV_RESULT_TEMPORARILY_REJECTED: return "TEMPORARILY_REJECTED";
    case MAV_RESULT_DENIED: return "DENIED";
    case MAV_RESULT_UNSUPPORTED: return "UNSUPPORTED";
    case MAV_RESULT_FAILED: return "FAILED";
    case MAV_RESULT_IN_PROGRESS: return "IN_PROGRESS";
    default: return "UNKNOWN";
  }
}

std::optional<uint16_t> command_by_name(std::string_view s) {
  if (s.empty() || s.size() > 64) return std::nullopt;
  unsigned value = 0;
  const auto* end = s.data() + s.size();
  if (auto [p, ec] = std::from_chars(s.data(), end, value); ec == std::errc{} && p == end) {
    if (value > 65535) return std::nullopt;
    return static_cast<uint16_t>(value);
  }
  std::string up(s);
  std::transform(up.begin(), up.end(), up.begin(), [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
  if (!up.starts_with("MAV_CMD_")) up = "MAV_CMD_" + up;
  for (const auto& c : generated::kMavCmds) {
    if (c.name == up) return c.value;
  }
  return std::nullopt;
}

std::string command_full_name(uint16_t command) {
  for (const auto& c : generated::kMavCmds) {
    if (c.value == command) return std::string(c.name);
  }
  return fmt::format("CMD_{}", command);
}

namespace {
// Reads one element of a field from a zero-padded payload (MAVLink is little-endian, as are our targets).
template <typename T>
T read_at(const uint8_t* p) {
  T v;
  std::memcpy(&v, p, sizeof v);
  return v;
}

size_t type_size(mavlink_message_type_t t) {
  switch (t) {
    case MAVLINK_TYPE_CHAR: case MAVLINK_TYPE_UINT8_T: case MAVLINK_TYPE_INT8_T: return 1;
    case MAVLINK_TYPE_UINT16_T: case MAVLINK_TYPE_INT16_T: return 2;
    case MAVLINK_TYPE_UINT32_T: case MAVLINK_TYPE_INT32_T: case MAVLINK_TYPE_FLOAT: return 4;
    case MAVLINK_TYPE_UINT64_T: case MAVLINK_TYPE_INT64_T: case MAVLINK_TYPE_DOUBLE: return 8;
  }
  return 1;
}

void append_value(std::string& out, mavlink_message_type_t t, const uint8_t* p) {
  switch (t) {
    case MAVLINK_TYPE_CHAR: out += fmt::format("{}", static_cast<int>(read_at<char>(p))); break;
    case MAVLINK_TYPE_UINT8_T: out += fmt::format("{}", read_at<uint8_t>(p)); break;
    case MAVLINK_TYPE_INT8_T: out += fmt::format("{}", read_at<int8_t>(p)); break;
    case MAVLINK_TYPE_UINT16_T: out += fmt::format("{}", read_at<uint16_t>(p)); break;
    case MAVLINK_TYPE_INT16_T: out += fmt::format("{}", read_at<int16_t>(p)); break;
    case MAVLINK_TYPE_UINT32_T: out += fmt::format("{}", read_at<uint32_t>(p)); break;
    case MAVLINK_TYPE_INT32_T: out += fmt::format("{}", read_at<int32_t>(p)); break;
    case MAVLINK_TYPE_UINT64_T: out += fmt::format("{}", read_at<uint64_t>(p)); break;
    case MAVLINK_TYPE_INT64_T: out += fmt::format("{}", read_at<int64_t>(p)); break;
    case MAVLINK_TYPE_FLOAT: out += fmt::format("{:.6g}", read_at<float>(p)); break;
    case MAVLINK_TYPE_DOUBLE: out += fmt::format("{:.9g}", read_at<double>(p)); break;
  }
}
}  // namespace

std::string to_text(const mavlink_message_t& msg) {
  const mavlink_message_info_t* info = mavlink_get_message_info(&msg);
  if (!info) return fmt::format("MSG_{} ({} bytes, not in the dialect)", msg.msgid, msg.len);
  // MAVLink 2 drops trailing zero bytes on the wire: pad the payload back to full size with zeros.
  std::array<uint8_t, MAVLINK_MAX_PAYLOAD_LEN + 8> pl{};
  std::memcpy(pl.data(), _MAV_PAYLOAD(&msg), std::min<size_t>(msg.len, MAVLINK_MAX_PAYLOAD_LEN));
  std::string out = fmt::format("{} {{", info->name);
  for (unsigned i = 0; i < info->num_fields; ++i) {
    const auto& f = info->fields[i];
    const size_t sz = type_size(f.type);
    const size_t n = f.array_length ? f.array_length : 1;
    if (f.wire_offset + sz * n > MAVLINK_MAX_PAYLOAD_LEN) continue;  // malformed table entry: never read past the buffer
    out += fmt::format("{}{}: ", i ? ", " : "", f.name);
    const uint8_t* p = pl.data() + f.wire_offset;
    if (f.type == MAVLINK_TYPE_CHAR && f.array_length) {
      std::string text(reinterpret_cast<const char*>(p), strnlen(reinterpret_cast<const char*>(p), n));
      for (auto& c : text) {
        if (!std::isprint(static_cast<unsigned char>(c))) c = '?';
      }
      out += fmt::format("\"{}\"", text);
    } else if (f.array_length) {
      out += "[";
      for (size_t k = 0; k < n; ++k) {
        if (k) out += ", ";
        append_value(out, f.type, p + k * sz);
      }
      out += "]";
    } else {
      append_value(out, f.type, p);
    }
  }
  out += "}";
  return out;
}

std::vector<uint8_t> to_bytes(const mavlink_message_t& msg) {
  std::vector<uint8_t> buf(MAVLINK_MAX_PACKET_LEN);
  const uint16_t n = mavlink_msg_to_send_buffer(buf.data(), &msg);
  buf.resize(n);
  return buf;
}

namespace {
constexpr std::array<std::pair<uint32_t, std::string_view>, 20> kCopterModes{{
    {0, "STABILIZE"}, {1, "ACRO"},      {2, "ALT_HOLD"},   {3, "AUTO"},     {4, "GUIDED"},
    {5, "LOITER"},    {6, "RTL"},       {7, "CIRCLE"},     {9, "LAND"},     {11, "DRIFT"},
    {13, "SPORT"},    {14, "FLIP"},     {15, "AUTOTUNE"},  {16, "POSHOLD"}, {17, "BRAKE"},
    {18, "THROW"},    {19, "AVOID_ADSB"}, {20, "GUIDED_NOGPS"}, {21, "SMART_RTL"}, {27, "AUTO_RTL"},
}};
}  // namespace

std::optional<uint32_t> copter_mode_number(std::string_view name) {
  std::string up(name);
  std::transform(up.begin(), up.end(), up.begin(), [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
  for (const auto& [n, s] : kCopterModes) {
    if (s == up) return n;
  }
  return std::nullopt;
}

std::string copter_mode_name(uint32_t custom_mode) {
  for (const auto& [n, s] : kCopterModes) {
    if (n == custom_mode) return std::string(s);
  }
  return fmt::format("MODE_{}", custom_mode);
}

}  // namespace rs::mav
