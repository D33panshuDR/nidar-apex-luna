// MAVLINK_USE_MESSAGE_INFO pulls in the name tables; only this translation unit needs them.
#define MAVLINK_USE_MESSAGE_INFO
#include "rs/mavlink/util.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <utility>

#include <fmt/format.h>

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
