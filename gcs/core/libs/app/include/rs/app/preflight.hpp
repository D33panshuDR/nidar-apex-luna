#pragma once
// Pre-flight checklist: what an operator should know before taking one drone off. The evaluation is a pure
// function; GcsApp::preflight collects the input (it reads parameters from the autopilot).

#include <map>
#include <optional>
#include <string>
#include <vector>

#include "rs/app/mission_desk.hpp"
#include "rs/common/config.hpp"
#include "rs/fleet/fleet.hpp"

namespace rs::app {

enum class CheckResult : uint8_t {
  kPass,
  kWarn,     // can fly, but the operator should know
  kFail,     // do not take off
  kUnknown,  // could not be checked
};
std::string_view to_string(CheckResult r);

struct PreflightCheck {
  std::string id;      // stable: link, uplink, position, geofence, battery, batt_failsafe, gcs_failsafe, rc_failsafe,
                       // arming_checks, autopilot_fence, rs_air
  std::string label;
  CheckResult result{CheckResult::kUnknown};
  std::string detail;
};

struct PreflightInput {
  fleet::VehicleView view;
  bool duplicate_gcs{false};  // another ground station with our sysid was heard
  std::map<std::string, float> params;  // autopilot parameters that answered
  std::optional<ModuleRow> module;
  TimePoint now{};
};

/// Autopilot parameters the checklist wants. ARMING_SKIPCHK (ArduPilot 4.7+) and ARMING_CHECK (older) are
/// alternatives: a vehicle has one of them.
const std::vector<std::string>& preflight_params();

/// @brief Evaluate every check; the order is the order to fix things in.
std::vector<PreflightCheck> evaluate_preflight(const PreflightInput& in, const PolicyConfig& policy);
/// @brief FAIL if any check failed, WARN if any warned or could not be checked, otherwise PASS.
CheckResult overall(const std::vector<PreflightCheck>& checks);

}  // namespace rs::app
