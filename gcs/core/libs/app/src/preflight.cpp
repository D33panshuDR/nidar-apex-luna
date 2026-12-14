#include "rs/app/preflight.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <utility>

#include <fmt/format.h>
#include <fmt/ranges.h>

namespace rs::app {

namespace {

using enum CheckResult;

std::optional<float> param(const PreflightInput& in, const std::string& name) {
  const auto it = in.params.find(name);
  return it == in.params.end() ? std::nullopt : std::optional(it->second);
}

PreflightCheck not_read(std::string id, std::string label, std::string_view name) {
  return {std::move(id), std::move(label), kUnknown, fmt::format("{} could not be read; check again once the link is healthy", name)};
}

PreflightCheck link(const PreflightInput& in) {
  PreflightCheck c{"link", "Link", kPass, fmt::format("loss {:.0f} %", in.view.link_loss_pct)};
  using enum comms::CompositeLinkState;
  if (!in.view.telem->connected || in.view.link == kNoLink) return {c.id, c.label, kFail, "not connected"};
  if (in.view.link != kIpHealthy) {
    c.result = kWarn;
    c.detail = fmt::format("{}, {}", comms::to_string(in.view.link), c.detail);
  }
  return c;
}

PreflightCheck uplink(const PreflightInput& in) {
  PreflightCheck c{"uplink", "Commands reach the drone", kUnknown, "no answer from the autopilot yet"};
  if (in.view.uplink == comms::UplinkState::kBlocked) {
    c.result = kFail;
    c.detail = in.duplicate_gcs ? "telemetry only: another ground station uses our sysid"
                                : "telemetry only: commands get no answer (see Diagnostics)";
  } else if (in.view.uplink == comms::UplinkState::kOk) {
    c.result = in.duplicate_gcs ? kWarn : kPass;
    c.detail = in.duplicate_gcs ? "works now, but another ground station uses our sysid"
                                : fmt::format("round trip {:.0f} ms", in.view.rtt_ms);
  }
  return c;
}

PreflightCheck position(const PreflightInput& in, const HealthPolicy& h) {
  const auto& t = *in.view.telem;
  PreflightCheck c{"position", "GPS and EKF", kPass, fmt::format("{} satellites, HDOP {:.1f}", t.sats, t.hdop)};
  if (t.gps_fix < 3) {
    c.result = kFail;
    c.detail = "no 3D GPS fix, " + c.detail;
  } else if (!t.ekf_ok) {
    c.result = kFail;
    c.detail = "EKF has no good position, " + c.detail;
  } else if (t.sats < h.min_sats || t.hdop > h.max_hdop) {
    c.result = kWarn;
    c.detail = fmt::format("weak GPS, {} (want {} and {:.1f})", c.detail, h.min_sats, h.max_hdop);
  }
  return c;
}

PreflightCheck geofence(const PreflightInput& in, const PolicyConfig& p) {
  PreflightCheck c{"geofence", "Geofence", kPass, ""};
  if (p.geofence.polygon.empty()) return {c.id, c.label, kWarn, "no geofence is set"};
  if (const auto st = fleet::check_start_position(*in.view.telem, p.geofence, p.failsafe.fence_margin_m); !st) {
    const auto& e = st.error();
    return {c.id, c.label, kFail, e.message};
  }
  if (in.view.config->band_m > p.geofence.max_alt_m) {
    return {c.id, c.label, kWarn,
            fmt::format("the drone's band {:.0f} m is above the fence ceiling {:.0f} m", in.view.config->band_m, p.geofence.max_alt_m)};
  }
  const auto& t = *in.view.telem;
  c.detail = fmt::format("inside, {:.0f} m from the edge, ceiling {:.0f} m",
                         geo::distance_to_boundary_m(p.geofence.polygon, {t.lat_deg, t.lon_deg}), p.geofence.max_alt_m);
  return c;
}

PreflightCheck battery(const PreflightInput& in, const HealthPolicy& h) {
  const auto& t = *in.view.telem;
  PreflightCheck c{"battery", "Battery", kPass, ""};
  if (t.battery_v <= 0 && t.battery_pct < 0) return {c.id, c.label, kUnknown, "no battery data"};
  c.detail = t.battery_pct < 0 ? fmt::format("{:.1f} V", t.battery_v) : fmt::format("{:.1f} V, {} %", t.battery_v, t.battery_pct);
  const auto low = param(in, "BATT_LOW_VOLT");
  if (low && *low > 0 && t.battery_v > 0 && t.battery_v <= *low) {
    c.result = kFail;
    c.detail += fmt::format(", at or below BATT_LOW_VOLT {:.1f} V", *low);
  } else if (t.battery_pct >= 0 && t.battery_pct < h.min_battery_pct) {
    c.result = kFail;
    c.detail += fmt::format(", below {:.0f} %", h.min_battery_pct);
  }
  return c;
}

PreflightCheck batt_failsafe(const PreflightInput& in) {
  const std::string id = "batt_failsafe", label = "Battery failsafe";
  const auto act = param(in, "BATT_FS_LOW_ACT"), volt = param(in, "BATT_LOW_VOLT");
  if (!act) return not_read(id, label, "BATT_FS_LOW_ACT");
  if (!volt) return not_read(id, label, "BATT_LOW_VOLT");
  if (*act == 0) return {id, label, kWarn, "BATT_FS_LOW_ACT = 0: the autopilot only warns on a low battery"};
  if (*volt <= 0) return {id, label, kWarn, "BATT_LOW_VOLT = 0: no reaction to low voltage"};
  return {id, label, kPass, fmt::format("action {:.0f} at {:.1f} V", *act, *volt)};
}

PreflightCheck enabled(const PreflightInput& in, std::string id, std::string label, const std::string& name, std::string_view off) {
  const auto v = param(in, name);
  if (!v) return not_read(std::move(id), std::move(label), name);
  if (*v == 0) return {std::move(id), std::move(label), kWarn, fmt::format("{} = 0: {}", name, off)};
  return {std::move(id), std::move(label), kPass, fmt::format("{} = {:.0f}", name, *v)};
}

PreflightCheck arming_checks(const PreflightInput& in) {
  const std::string id = "arming_checks", label = "Autopilot arming checks";
  // Bits of ARMING_SKIPCHK / ARMING_CHECK (AP_Arming.cpp); only the ones that matter on a copter are named.
  static constexpr std::array<std::pair<int, std::string_view>, 14> kNames{{
      {1, "barometer"}, {2, "compass"}, {3, "GPS"}, {4, "INS"}, {5, "parameters"}, {6, "RC"}, {7, "board voltage"},
      {8, "battery"}, {10, "logging"}, {11, "safety switch"}, {12, "GPS configuration"}, {13, "system"},
      {14, "mission"}, {15, "rangefinder"}}};
  if (const auto skip = param(in, "ARMING_SKIPCHK")) {
    if (*skip == 0) return {id, label, kPass, "none skipped"};
    if (*skip < 0) return {id, label, kWarn, "ARMING_SKIPCHK = -1: all optional checks are skipped"};
    const auto bits = static_cast<uint32_t>(*skip);
    std::vector<std::string_view> names;
    for (const auto& [bit, name] : kNames) {
      if (bits & (1u << bit)) names.push_back(name);
    }
    return {id, label, kWarn, fmt::format("ARMING_SKIPCHK = {} skips: {}", bits, names.empty() ? "other checks" : fmt::format("{}", fmt::join(names, ", ")))};
  }
  if (const auto check = param(in, "ARMING_CHECK")) {
    if (*check == 1) return {id, label, kPass, "all enabled"};
    if (*check == 0) return {id, label, kWarn, "ARMING_CHECK = 0: all checks are off"};
    return {id, label, kWarn, fmt::format("ARMING_CHECK = {:.0f}: only some checks are on", *check)};
  }
  return not_read(id, label, "ARMING_SKIPCHK / ARMING_CHECK");
}

PreflightCheck rs_air(const PreflightInput& in) {
  PreflightCheck c{"rs_air", "rs_air on the drone", kPass, "running"};
  if (!in.module) return {c.id, c.label, kWarn, "not running: no detection or delivery"};
  const auto& m = *in.module;
  if (const double age = std::chrono::duration<double>(in.now - m.last_rx).count(); age > 5.0) {
    return {c.id, c.label, kWarn, fmt::format("silent for {:.0f} s", age)};
  }
  const bool scout = in.view.config->role == VehicleRole::kScout;
  std::vector<std::string_view> bad;
  if (!(m.health & 0x01)) bad.emplace_back("no flight controller link");
  if (!(m.health & 0x02)) bad.emplace_back("does not hear this GCS");
  if (scout && !(m.health & 0x04)) bad.emplace_back("detector not ready");
  if (!scout && !(m.health & 0x08)) bad.emplace_back("payload not ready");
  if (!bad.empty()) return {c.id, c.label, kWarn, fmt::format("{}", fmt::join(bad, ", "))};
  return c;
}

}  // namespace

std::string_view to_string(CheckResult r) {
  switch (r) {
    case kPass: return "PASS";
    case kWarn: return "WARN";
    case kFail: return "FAIL";
    case kUnknown: return "UNKNOWN";
  }
  return "?";
}

const std::vector<std::string>& preflight_params() {
  static const std::vector<std::string> kParams{"FS_GCS_ENABLE",   "FS_THR_ENABLE",  "ARMING_SKIPCHK", "ARMING_CHECK",
                                                "BATT_FS_LOW_ACT", "BATT_LOW_VOLT", "FENCE_ENABLE"};
  return kParams;
}

std::vector<PreflightCheck> evaluate_preflight(const PreflightInput& in, const PolicyConfig& p) {
  return {
      link(in),
      uplink(in),
      position(in, p.health),
      geofence(in, p),
      battery(in, p.health),
      batt_failsafe(in),
      enabled(in, "gcs_failsafe", "GCS failsafe", "FS_GCS_ENABLE", "the drone keeps flying if this GCS is lost"),
      enabled(in, "rc_failsafe", "RC failsafe", "FS_THR_ENABLE", "the drone keeps flying if the RC is lost"),
      arming_checks(in),
      enabled(in, "autopilot_fence", "Autopilot's own fence", "FENCE_ENABLE", "only this GCS watches the fence, so nothing does when the link is lost"),
      rs_air(in),
  };
}

CheckResult overall(const std::vector<PreflightCheck>& checks) {
  const auto any = [&](CheckResult r) { return std::ranges::any_of(checks, [r](const auto& c) { return c.result == r; }); };
  if (any(kFail)) return kFail;
  return any(kWarn) || any(kUnknown) ? kWarn : kPass;
}

}  // namespace rs::app
