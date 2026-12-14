#pragma once
// Parameter files: the NAME,VALUE text that Mission Planner, QGroundControl's .param export and MAVProxy share.
// Presets are such files in <config>/params/<name>.param.

#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "rs/common/error.hpp"

namespace rs::app {

using ParamValues = std::map<std::string, float>;

/// @brief Read NAME,VALUE or NAME VALUE lines; `#` starts a comment.
/// @return kInvalidArgument naming the first bad line, or that the file sets nothing
Result<ParamValues> parse_params(std::string_view text);
std::string format_params(const ParamValues& values, std::string_view comment);

/// The parameter holding the vehicle's own MAVLink ID. Only the sysid change may write it: the fleet entry must follow.
bool is_sysid_param(std::string_view name);
/// Belongs to one airframe (calibration, sensor IDs, statistics, MAVLink IDs): not to be copied from another drone.
bool is_unit_param(std::string_view name);

struct ParamDiff {
  std::string name;
  std::optional<float> current;  // empty: the vehicle has no such parameter
  float wanted{0};
  bool unit_specific{false};
};
/// The parameters of `wanted` the vehicle does not have at that value, by name.
std::vector<ParamDiff> diff_params(const ParamValues& current, const ParamValues& wanted);

/// Preset names become file names: 1-40 letters, digits, `_` or `-`.
Status validate_preset_name(std::string_view name);
std::filesystem::path preset_path(const std::filesystem::path& config_dir, std::string_view name);
/// Names of the saved presets, sorted. A missing directory means none.
std::vector<std::string> list_presets(const std::filesystem::path& config_dir);

}  // namespace rs::app
