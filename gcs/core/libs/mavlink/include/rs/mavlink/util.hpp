#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "rs/mavlink/mavlink.hpp"

namespace rs::mav {

// Message name from the dialect ("GLOBAL_POSITION_INT"), or "MSG_<id>" if unknown.
std::string msg_name(uint32_t msgid);
std::optional<uint32_t> msg_id(std::string_view name);
std::string command_name(uint32_t command);
std::string_view result_name(uint8_t mav_result);

// MAV_CMD lookup for the console: "MAV_CMD_DO_SET_SERVO", "do_set_servo" (prefix optional, any case) or "183".
std::optional<uint16_t> command_by_name(std::string_view name_or_number);
// Full enum name ("MAV_CMD_DO_SET_SERVO"), or "CMD_<n>" if the dialect does not define it.
std::string command_full_name(uint16_t command);

// One line of human-readable text with every field of any message in the dialect:
// "ATTITUDE {time_boot_ms: 1234, roll: 0.01, ...}". char arrays print as strings, other arrays as [a, b].
std::string to_text(const mavlink_message_t& msg);

// Serialises a finalised message to wire bytes.
std::vector<uint8_t> to_bytes(const mavlink_message_t& msg);

// ArduCopter flight modes (custom_mode numbers).
std::optional<uint32_t> copter_mode_number(std::string_view name);  // case-insensitive
std::string copter_mode_name(uint32_t custom_mode);

}  // namespace rs::mav
