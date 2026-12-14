#include "rs/app/param_file.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>

#include <fmt/format.h>

#include "rs/vehicle/param_service.hpp"

namespace rs::app {

namespace {
constexpr std::string_view kBlank = " \t\r,";

// Cuts the next field off the front of `line`.
std::string_view next_field(std::string_view& line) {
  const size_t from = std::min(line.find_first_not_of(kBlank), line.size());
  line.remove_prefix(from);
  const size_t len = std::min(line.find_first_of(kBlank), line.size());
  const auto field = line.substr(0, len);
  line.remove_prefix(len);
  return field;
}

bool valid_name(std::string_view n) {
  return !n.empty() && n.size() <= 16 && std::ranges::all_of(n, [](unsigned char c) { return std::isupper(c) || std::isdigit(c) || c == '_'; });
}
}  // namespace

Result<ParamValues> parse_params(std::string_view text) {
  ParamValues out;
  if (text.starts_with("\xEF\xBB\xBF")) text.remove_prefix(3);  // Windows editors add a byte order mark
  int number = 0;
  while (!text.empty()) {
    ++number;
    const size_t nl = text.find('\n');
    auto line = text.substr(0, nl);
    text.remove_prefix(nl == std::string_view::npos ? text.size() : nl + 1);
    line = line.substr(0, line.find('#'));
    const auto name = next_field(line);
    if (name.empty()) continue;
    const auto value = next_field(line);
    float v = 0;
    const auto [end, ec] = std::from_chars(value.data(), value.data() + value.size(), v);
    if (!valid_name(name) || value.empty() || ec != std::errc{} || end != value.data() + value.size() || !std::isfinite(v) ||
        !next_field(line).empty()) {
      return fail(make_error(ErrorCode::kInvalidArgument, fmt::format("line {} is not NAME,VALUE", number)));
    }
    out[std::string(name)] = v;
  }
  if (out.empty()) return fail(ErrorCode::kInvalidArgument, "the file sets no parameters");
  return out;
}

std::string format_params(const ParamValues& values, std::string_view comment) {
  std::string out = fmt::format("# {}\n", comment);
  for (const auto& [name, value] : values) out += fmt::format("{},{}\n", name, value);
  return out;
}

bool is_sysid_param(std::string_view name) { return name == "MAV_SYSID" || name == "SYSID_THISMAV"; }

bool is_unit_param(std::string_view name) {
  if (is_sysid_param(name) || name == "MAV_GCS_SYSID" || name == "MAV_GCS_SYSID_HI" || name == "SYSID_MYGCS") return true;
  static constexpr std::array<std::string_view, 12> kPrefixes = {
      "STAT_",    "AHRS_TRIM_", "COMPASS_OFS", "COMPASS_DIA", "COMPASS_ODI",  "COMPASS_MOT",
      "COMPASS_SCALE", "COMPASS_DEV_ID", "COMPASS_PRIO", "INS_ACCSCAL", "INS_ACCOFFS", "INS_GYROFFS"};
  if (std::ranges::any_of(kPrefixes, [&](auto p) { return name.starts_with(p); })) return true;
  static constexpr std::array<std::string_view, 8> kInsParts = {"OFFS_", "SCAL_", "_ID", "_CALTEMP", "_GND_PRESS", "_DEVID", "_VOLT_MULT", "_AMP_PERVLT"};
  if (name.starts_with("INS_") || name.starts_with("BARO") || name.starts_with("BATT")) {
    return std::ranges::any_of(kInsParts, [&](auto p) { return name.contains(p); });
  }
  // Stick calibration: RC1_MIN, RC12_TRIM ...
  return name.starts_with("RC") && (name.ends_with("_MIN") || name.ends_with("_MAX") || name.ends_with("_TRIM"));
}

std::vector<ParamDiff> diff_params(const ParamValues& current, const ParamValues& wanted) {
  std::vector<ParamDiff> out;
  for (const auto& [name, value] : wanted) {
    const auto it = current.find(name);
    if (it != current.end() && vehicle::param_equal(it->second, value)) continue;
    out.push_back({name, it == current.end() ? std::nullopt : std::optional(it->second), value, is_unit_param(name)});
  }
  return out;
}

Status validate_preset_name(std::string_view name) {
  const bool good = !name.empty() && name.size() <= 40 &&
                    std::ranges::all_of(name, [](unsigned char c) { return std::isalnum(c) || c == '_' || c == '-'; });
  return good ? ok() : Status(fail(ErrorCode::kInvalidArgument, "preset names are 1-40 letters, digits, _ or -"));
}

std::filesystem::path preset_path(const std::filesystem::path& config_dir, std::string_view name) {
  return config_dir / "params" / fmt::format("{}.param", name);
}

std::vector<std::string> list_presets(const std::filesystem::path& config_dir) {
  std::vector<std::string> out;
  std::error_code ec;
  for (std::filesystem::directory_iterator it(config_dir / "params", ec), end; !ec && it != end; it.increment(ec)) {
    const auto stem = it->path().stem().string();
    if (it->path().extension() == ".param" && validate_preset_name(stem)) out.push_back(stem);
  }
  std::ranges::sort(out);
  return out;
}

}  // namespace rs::app
