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

// Serialises a finalised message to wire bytes.
std::vector<uint8_t> to_bytes(const mavlink_message_t& msg);

// ArduCopter flight modes (custom_mode numbers).
std::optional<uint32_t> copter_mode_number(std::string_view name);  // case-insensitive
std::string copter_mode_name(uint32_t custom_mode);

}  // namespace rs::mav
