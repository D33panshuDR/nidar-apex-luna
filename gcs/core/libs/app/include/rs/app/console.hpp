#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "rs/common/error.hpp"

/// @brief MAVLink console grammar (MAVProxy-style) for one drone.
///
/// The parser is pure: it turns one line into a validated Command, and knows nothing about vehicles or links.
/// `api::ConsoleSvc` executes Commands through FleetCommander (so policy, audit and route cancelling apply)
/// and streams the results. See docs/how-to/use-the-mavlink-console.md.
namespace rs::app::console {

enum class Verb {
  kHelp, kArm, kDisarm, kMode, kTakeoff, kHold, kRtl, kLand, kServo, kParamGet, kParamSet,
  kLong,     // COMMAND_LONG with any MAV_CMD (dev profile)
  kRequest,  // MAV_CMD_REQUEST_MESSAGE (dev profile)
  kRate,     // MAV_CMD_SET_MESSAGE_INTERVAL (dev profile)
  kWatch,    // print incoming messages (read-only)
};

/// @brief One parsed console line. Only the fields of its verb are meaningful.
struct Command {
  Verb verb{Verb::kHelp};
  bool force{false};                ///< arm/disarm force
  std::string text;                 ///< mode name, param name
  float value{0};                   ///< takeoff altitude, param value
  uint16_t mav_cmd{0};              ///< long
  std::array<float, 7> params{};    ///< long, request, rate (filled for the MAV_CMD sent)
  uint8_t channel{0};               ///< servo
  uint16_t pwm{0};                  ///< servo
  std::vector<uint32_t> msgids;     ///< watch filter (empty = all), request/rate target
  float rate_hz{2};                 ///< watch: most lines per second for each message type
  float duration_s{0};              ///< watch: stop after this long (0 = until cancelled)

  /// True for commands that send a raw MAV_CMD and therefore need the dev profile.
  bool raw() const { return verb == Verb::kLong || verb == Verb::kRequest || verb == Verb::kRate; }
};

/// @brief Parses one console line.
/// @return the command, or kInvalidArgument with a message that says what was expected.
[[nodiscard]] Result<Command> parse(std::string_view line);

/// @brief The `help` text: every command with its arguments.
std::string help_text();

inline constexpr size_t kMaxLine = 512;

}  // namespace rs::app::console
