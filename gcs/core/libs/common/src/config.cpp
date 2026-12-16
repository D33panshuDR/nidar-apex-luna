#include "rs/common/config.hpp"

#include <algorithm>
#include <cmath>
#include <cctype>
#include <set>

#include <fmt/format.h>
#include <yaml-cpp/yaml.h>

namespace rs {

const VehicleConfig* FleetConfig::find(std::string_view key) const {
  for (const auto& v : vehicles) {
    if (v.callsign == key || std::to_string(v.id.sysid) == key) return &v;
  }
  return nullptr;
}

const VehicleConfig* FleetConfig::find(VehicleId id) const {
  for (const auto& v : vehicles) {
    if (v.id == id) return &v;
  }
  return nullptr;
}

int FleetConfig::lora_slot(const VehicleConfig& vc) const {
  if (vc.lora_slot) return *vc.lora_slot;
  int below = 0;
  for (const auto& v : vehicles) below += v.id.sysid < vc.id.sysid ? 1 : 0;
  return below;
}

geo::LatLon FleetConfig::pad_cell_position(int row, int col) const {
  return geo::offset(pad_center, (col - 1) * pad_cell_m, (1 - row) * pad_cell_m);
}

namespace {

// Collects every validation error with its YAML path.
class Reader {
 public:
  explicit Reader(std::string file) : file_(std::move(file)) {}

  template <class T>
  void req(const YAML::Node& n, const std::string& key, T& out, const std::string& path) {
    if (!n || !n[key]) {
      err(path + "." + key, "missing required key");
      return;
    }
    get(n[key], out, path + "." + key);
  }

  template <class T>
  void opt(const YAML::Node& n, const std::string& key, T& out, const std::string& path) {
    if (n && n[key]) get(n[key], out, path + "." + key);
  }

  template <class T>
  void get(const YAML::Node& n, T& out, const std::string& path) {
    try {
      out = n.as<T>();
    } catch (const YAML::Exception& e) {
      err(path, fmt::format("wrong type ({})", e.msg));
    }
  }

  void latlon(const YAML::Node& n, geo::LatLon& out, const std::string& path) {
    req(n, "lat", out.lat_deg, path);
    req(n, "lon", out.lon_deg, path);
    if (out.lat_deg < -90 || out.lat_deg > 90) err(path + ".lat", "out of range");
    if (out.lon_deg < -180 || out.lon_deg > 180) err(path + ".lon", "out of range");
  }

  void err(const std::string& path, const std::string& msg) { errors.push_back(fmt::format("{}: {}: {}", file_, path, msg)); }

  std::vector<std::string> errors;

 private:
  std::string file_;
};

std::optional<YAML::Node> load_yaml(const std::filesystem::path& p, std::vector<std::string>& errors) {
  try {
    return YAML::LoadFile(p.string());
  } catch (const YAML::BadFile&) {
    errors.push_back(fmt::format("{}: cannot open file", p.string()));
  } catch (const YAML::Exception& e) {
    errors.push_back(fmt::format("{}: parse error: {}", p.string(), e.what()));
  }
  return std::nullopt;
}

void read_fleet(const YAML::Node& root, FleetConfig& f, Reader& r) {
  r.latlon(root["mission_origin"], f.origin, "mission_origin");
  r.opt(root["mission_origin"], "alt_amsl_m", f.origin_alt_amsl_m, "mission_origin");
  int gcs_sysid = 255;
  int gcs_compid = 190;
  r.opt(root["gcs"], "sysid", gcs_sysid, "gcs");
  r.opt(root["gcs"], "compid", gcs_compid, "gcs");
  if (gcs_sysid < 1 || gcs_sysid > 255) r.err("gcs.sysid", "must be 1..255");
  f.gcs_sysid = static_cast<uint8_t>(gcs_sysid);
  f.gcs_compid = static_cast<uint8_t>(gcs_compid);
  r.latlon(root["pad"]["center"], f.pad_center, "pad.center");
  r.opt(root["pad"], "cell_m", f.pad_cell_m, "pad");
  if (f.pad_cell_m <= 0) r.err("pad.cell_m", "must be > 0");

  const YAML::Node vs = root["vehicles"];
  if (!vs || !vs.IsSequence() || vs.size() == 0) {
    r.err("vehicles", "must be a non-empty list");
    return;
  }
  std::set<int> sysids;
  std::set<std::string> callsigns;
  std::set<int> ports;
  std::set<std::pair<int, int>> cells;
  for (size_t i = 0; i < vs.size(); ++i) {
    const std::string p = fmt::format("vehicles[{}]", i);
    const YAML::Node v = vs[i];
    VehicleConfig vc;
    int sysid = 0;
    int port = 0;
    std::string role;
    r.req(v, "callsign", vc.callsign, p);
    r.req(v, "sysid", sysid, p);
    r.req(v, "role", role, p);
    r.req(v, "udp_port", port, p);
    r.req(v, "band_m", vc.band_m, p);
    r.opt(v, "udp_remote", vc.udp_remote, p);
    if (v["lora_slot"]) {
      int slot = -1;
      r.get(v["lora_slot"], slot, p + ".lora_slot");
      if (slot < 0 || slot > 31) r.err(p + ".lora_slot", "must be 0..31");
      vc.lora_slot = slot;
    }
    if (sysid < 1 || sysid > 250) r.err(p + ".sysid", "must be 1..250");
    if (sysid == gcs_sysid) r.err(p + ".sysid", "collides with the GCS sysid");
    if (!sysids.insert(sysid).second) r.err(p + ".sysid", fmt::format("duplicate sysid {}", sysid));
    if (!vc.callsign.empty() && !callsigns.insert(vc.callsign).second) {
      r.err(p + ".callsign", fmt::format("duplicate callsign {}", vc.callsign));
    }
    if (port < 1024 || port > 65535) r.err(p + ".udp_port", "must be 1024..65535");
    if (!ports.insert(port).second) r.err(p + ".udp_port", fmt::format("duplicate port {}", port));
    auto parsed_role = parse_role(role);
    if (!parsed_role) r.err(p + ".role", fmt::format("unknown role '{}' (scout|delivery)", role));
    if (vc.band_m <= 2 || vc.band_m > 120) r.err(p + ".band_m", "must be in (2, 120] m");
    vc.id = VehicleId{static_cast<uint8_t>(sysid)};
    vc.role = parsed_role.value_or(VehicleRole::kDelivery);
    vc.udp_port = static_cast<uint16_t>(port);
    if (v["pad_cell"] && v["pad_cell"].IsSequence() && v["pad_cell"].size() == 2) {
      r.get(v["pad_cell"][0], vc.pad_row, p + ".pad_cell[0]");
      r.get(v["pad_cell"][1], vc.pad_col, p + ".pad_cell[1]");
      if (vc.pad_row < 0 || vc.pad_row > 2 || vc.pad_col < 0 || vc.pad_col > 2) r.err(p + ".pad_cell", "must be in 0..2");
      if (!cells.insert({vc.pad_row, vc.pad_col}).second) r.err(p + ".pad_cell", "cell used twice");
    } else {
      r.err(p + ".pad_cell", "must be [row, col]");
    }
    if (const YAML::Node kits = v["kits"]) {
      std::set<int> slots;
      for (size_t k = 0; k < kits.size(); ++k) {
        const std::string kp = fmt::format("{}.kits[{}]", p, k);
        int slot = -1;
        int ch = 0;
        int rel = 1900;
        int lock = 1100;
        r.req(kits[k], "slot", slot, kp);
        r.req(kits[k], "servo_channel", ch, kp);
        r.opt(kits[k], "release_pwm", rel, kp);
        r.opt(kits[k], "locked_pwm", lock, kp);
        if (!slots.insert(slot).second) r.err(kp + ".slot", "duplicate slot");
        if (ch < 1 || ch > 16) r.err(kp + ".servo_channel", "must be 1..16");
        if (rel < 800 || rel > 2200 || lock < 800 || lock > 2200) r.err(kp, "PWM must be 800..2200");
        vc.kits.push_back({static_cast<uint8_t>(slot), static_cast<uint8_t>(ch), static_cast<uint16_t>(rel),
                           static_cast<uint16_t>(lock)});
      }
    }
    if (vc.role == VehicleRole::kDelivery && vc.kits.empty()) r.err(p + ".kits", "delivery vehicle needs kit slots");
    f.vehicles.push_back(std::move(vc));
  }
}

void read_geofence(const YAML::Node& root, GeofencePolicy& fence, Reader& r) {
  const YAML::Node g = root["geofence"];
  r.opt(g, "max_alt_m", fence.max_alt_m, "geofence");
  if (g && g["polygon"]) {
    const YAML::Node poly = g["polygon"];
    for (size_t i = 0; i < poly.size(); ++i) {
      geo::LatLon ll;
      r.latlon(poly[i], ll, fmt::format("geofence.polygon[{}]", i));
      fence.polygon.vertices.push_back(ll);
    }
    if (poly.size() > 0 && poly.size() < 3) r.err("geofence.polygon", "needs at least 3 vertices");
  }
}

void read_policy(const YAML::Node& root, PolicyConfig& pc, Reader& r) {
  const YAML::Node c = root["comms"];
  r.opt(c, "heartbeat_hz", pc.comms.heartbeat_hz, "comms");
  r.opt(c, "link_down_after_s", pc.comms.link_down_after_s, "comms");
  r.opt(c, "link_up_after_s", pc.comms.link_up_after_s, "comms");
  r.opt(c, "recovering_hold_s", pc.comms.recovering_hold_s, "comms");
  r.opt(c, "degraded_loss_pct", pc.comms.degraded_loss_pct, "comms");
  r.opt(c, "recover_loss_pct", pc.comms.recover_loss_pct, "comms");
  r.opt(c, "degraded_rtt_ms", pc.comms.degraded_rtt_ms, "comms");
  r.opt(c, "loss_window_s", pc.comms.loss_window_s, "comms");
  r.opt(c, "timesync_period_s", pc.comms.timesync_period_s, "comms");
  r.opt(c, "uplink_timeout_s", pc.comms.uplink_timeout_s, "comms");
  r.opt(c, "queue_ttl_s", pc.comms.queue_ttl_s, "comms");
  if (pc.comms.heartbeat_hz < 0.5) r.err("comms.heartbeat_hz", "must be >= 0.5 (FS_GCS needs >= 1 Hz in practice)");
  if (pc.comms.uplink_timeout_s < 2 * pc.comms.timesync_period_s) {
    r.err("comms.uplink_timeout_s", "must be at least twice timesync_period_s");
  }
  if (pc.comms.link_down_after_s <= 0) r.err("comms.link_down_after_s", "must be > 0");

  const YAML::Node cm = root["commands"];
  r.opt(cm, "ack_timeout_ms", pc.commands.ack_timeout_ms, "commands");
  r.opt(cm, "max_retries", pc.commands.max_retries, "commands");
  r.opt(cm, "temp_rejected_backoff_ms", pc.commands.temp_rejected_backoff_ms, "commands");
  r.opt(cm, "mode_verify_ms", pc.commands.mode_verify_ms, "commands");
  r.opt(cm, "queue_limit", pc.commands.queue_limit, "commands");
  if (pc.commands.ack_timeout_ms < 50) r.err("commands.ack_timeout_ms", "must be >= 50");
  if (pc.commands.max_retries < 0 || pc.commands.max_retries > 10) r.err("commands.max_retries", "must be 0..10");

  if (const YAML::Node rates = root["telemetry"]["rates_hz"]) {
    for (auto it = rates.begin(); it != rates.end(); ++it) {
      double hz = 0;
      r.get(it->second, hz, "telemetry.rates_hz." + it->first.as<std::string>());
      pc.telemetry.rates_hz[it->first.as<std::string>()] = hz;
    }
  }

  const YAML::Node h = root["health"];
  r.opt(h, "max_hdop", pc.health.max_hdop, "health");
  r.opt(h, "min_sats", pc.health.min_sats, "health");
  r.opt(h, "min_battery_pct", pc.health.min_battery_pct, "health");
  r.opt(h, "vehicle_lost_s", pc.health.vehicle_lost_s, "health");
  r.opt(h, "vehicle_lost_lora_s", pc.health.vehicle_lost_lora_s, "health");

  const YAML::Node fs = root["failsafe"];
  r.opt(fs, "enabled", pc.failsafe.enabled, "failsafe");
  r.opt(fs, "eval_hz", pc.failsafe.eval_hz, "failsafe");
  r.opt(fs, "low_battery_pct", pc.failsafe.low_battery_pct, "failsafe");
  r.opt(fs, "critical_battery_pct", pc.failsafe.critical_battery_pct, "failsafe");
  r.opt(fs, "fence_margin_m", pc.failsafe.fence_margin_m, "failsafe");
  if (pc.failsafe.critical_battery_pct >= pc.failsafe.low_battery_pct) {
    r.err("failsafe.critical_battery_pct", "must be below low_battery_pct");
  }
  if (pc.failsafe.eval_hz <= 0) r.err("failsafe.eval_hz", "must be > 0");

  const YAML::Node d = root["deconfliction"];
  r.opt(d, "min_horizontal_m", pc.deconfliction.min_horizontal_m, "deconfliction");
  r.opt(d, "min_vertical_m", pc.deconfliction.min_vertical_m, "deconfliction");
  r.opt(d, "airborne_alt_m", pc.deconfliction.airborne_alt_m, "deconfliction");

  read_geofence(root, pc.geofence, r);

  const YAML::Node lo = root["lora"];
  r.opt(lo, "enabled", pc.lora.enabled, "lora");
  r.opt(lo, "device", pc.lora.device, "lora");
  r.opt(lo, "key_env", pc.lora.key_env, "lora");
  r.opt(lo, "slot_ms", pc.lora.slot_ms, "lora");
  r.opt(lo, "window_ms", pc.lora.window_ms, "lora");
  r.opt(lo, "resync_s", pc.lora.resync_s, "lora");
  r.opt(lo, "link_down_after_s", pc.comms.lora_link_down_after_s, "lora");
  if (lo && lo["module"]) {
    for (auto it = lo["module"].begin(); it != lo["module"].end(); ++it) {
      const auto key = it->first.as<std::string>();
      std::string value;
      r.get(it->second, value, "lora.module." + key);
      std::string norm;
      for (const char ch : key) {
        if (std::isalnum(static_cast<unsigned char>(ch))) norm.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(ch))));
      }
      // role, confirm and baud, and the aliases tarang accepts for them
      static const std::set<std::string> kOwned{"role", "mode", "connectiontype", "confirm", "confirmmessage", "ack", "baud", "baudrate"};
      if (kOwned.contains(norm)) r.err("lora.module." + key, "set by rs_core, not configurable");
      pc.lora.module[key] = value;
    }
  }
  if (pc.lora.enabled && pc.lora.device.empty()) r.err("lora.device", "required when lora.enabled");
  if (pc.lora.slot_ms < 50 || pc.lora.slot_ms > 2550) r.err("lora.slot_ms", "must be 50..2550");
  if (pc.lora.window_ms < 100 || pc.lora.window_ms > 2550) r.err("lora.window_ms", "must be 100..2550");
  if (pc.comms.lora_link_down_after_s <= 0) r.err("lora.link_down_after_s", "must be > 0");
}

void read_profile(const YAML::Node& root, ProfileConfig& p, Reader& r) {
  r.req(root, "name", p.name, "");
  r.opt(root, "dev_service", p.dev_service, "");
  r.opt(root, "interventions_need_confirm", p.interventions_need_confirm, "");
  r.opt(root, "grpc_listen", p.grpc_listen, "");
  r.opt(root, "grpc_reflection", p.grpc_reflection, "");
  r.opt(root, "log_level", p.log_level, "");
}

}  // namespace

Result<Config> load_config(const std::filesystem::path& dir, std::string_view profile) {
  Config cfg;
  cfg.dir = dir;
  std::vector<std::string> errors;

  const auto fleet_path = dir / "fleet.yaml";
  const auto policy_path = dir / "policy.yaml";
  const auto profile_path = dir / "profiles" / (std::string(profile) + ".yaml");

  if (auto y = load_yaml(fleet_path, errors)) {
    Reader r(fleet_path.filename().string());
    read_fleet(*y, cfg.fleet, r);
    errors.insert(errors.end(), r.errors.begin(), r.errors.end());
  }
  if (auto y = load_yaml(policy_path, errors)) {
    Reader r(policy_path.filename().string());
    read_policy(*y, cfg.policy, r);
    errors.insert(errors.end(), r.errors.begin(), r.errors.end());
  }
  if (auto y = load_yaml(profile_path, errors)) {
    Reader r("profiles/" + profile_path.filename().string());
    read_profile(*y, cfg.profile, r);
    errors.insert(errors.end(), r.errors.begin(), r.errors.end());
  }

  if (!errors.empty()) {
    std::string all;
    for (const auto& e : errors) all += "\n  - " + e;
    return fail(ErrorCode::kConfig, fmt::format("{} configuration error(s):{}", errors.size(), all));
  }
  return cfg;
}

Status validate_geofence(const GeofencePolicy& f) {
  const auto bad = [](std::string why) { return fail(make_error(ErrorCode::kInvalidArgument, std::move(why))); };
  const auto& v = f.polygon.vertices;
  if (!(f.max_alt_m > 0 && f.max_alt_m <= 120)) return bad("geofence ceiling must be in (0, 120] m");
  if (v.size() < 3 || v.size() > kMaxFenceVertices) return bad(fmt::format("geofence needs 3 to {} corners", kMaxFenceVertices));
  for (size_t i = 0; i < v.size(); ++i) {
    if (!(std::abs(v[i].lat_deg) <= 90 && std::abs(v[i].lon_deg) <= 180)) return bad(fmt::format("geofence corner {} is out of range", i + 1));
  }
  if (!geo::is_simple(f.polygon)) return bad("geofence edges cross or a corner repeats; enter the corners in order around the field");
  return ok();
}

Result<std::string> replace_geofence(std::string_view text, const GeofencePolicy& fence) {
  std::string block = fmt::format("geofence:\n  max_alt_m: {}\n  polygon:\n", fence.max_alt_m);
  for (const auto& v : fence.polygon.vertices) block += fmt::format("    - {{lat: {:.7f}, lon: {:.7f}}}\n", v.lat_deg, v.lon_deg);

  // The section runs from its key to its last indented line. Top-level comments and blank lines after that
  // belong to whatever follows.
  std::string out;
  std::string held;
  bool inside = false;
  bool replaced = false;
  for (size_t pos = 0; pos < text.size();) {
    const size_t nl = text.find('\n', pos);
    const std::string_view line = text.substr(pos, nl == std::string_view::npos ? text.size() - pos : nl - pos + 1);
    pos += line.size();
    if (!inside && line.starts_with("geofence:")) {
      inside = true;
      replaced = true;
      out += block;
      continue;
    }
    if (inside) {
      if (line.starts_with(' ') || line.starts_with('\t') || line.starts_with('-')) {
        held.clear();
        continue;
      }
      if (line.starts_with('#') || line.find_first_not_of("\r\n") == std::string_view::npos) {
        held += line;
        continue;
      }
      inside = false;
      out += held;
    }
    out += line;
  }
  if (inside) out += held;
  if (!replaced) {
    if (!out.empty() && out.back() != '\n') out += '\n';
    out += "\n" + block;
  }

  try {
    GeofencePolicy back;
    Reader r("policy.yaml");
    read_geofence(YAML::Load(out), back, r);
    if (!r.errors.empty()) return fail(make_error(ErrorCode::kConfig, "policy.yaml would become invalid").with("error", r.errors.front()));
    const auto& a = back.polygon.vertices;
    const auto& b = fence.polygon.vertices;
    const bool same = std::abs(back.max_alt_m - fence.max_alt_m) < 1e-6 &&
                      std::equal(a.begin(), a.end(), b.begin(), b.end(), [](const auto& x, const auto& y) {
                        return std::abs(x.lat_deg - y.lat_deg) < 1e-7 && std::abs(x.lon_deg - y.lon_deg) < 1e-7;
                      });
    if (!same) return fail(make_error(ErrorCode::kConfig, "cannot place the geofence in this policy.yaml; edit it by hand"));
  } catch (const YAML::Exception& e) {
    return fail(make_error(ErrorCode::kConfig, "policy.yaml would not parse").with("error", e.what()));
  }
  return out;
}

namespace {

// The scalar's text in the file is replaced in place, found by the line and column the parser reports.
Result<std::string> replace_int_scalar(std::string_view text, const YAML::Node& node, int value) {
  const auto mark = node.Mark();
  size_t pos = 0;
  for (int line = 0; line < mark.line; ++line) {
    pos = text.find('\n', pos);
    if (pos == std::string_view::npos) return fail(ErrorCode::kConfig, "fleet.yaml: cannot locate the sysid");
    ++pos;
  }
  pos += static_cast<size_t>(mark.column);
  const std::string old = node.Scalar();
  if (text.substr(std::min(pos, text.size()), old.size()) != old) {
    return fail(ErrorCode::kConfig, "fleet.yaml: the sysid is not written as a plain number; edit the file by hand");
  }
  std::string out(text);
  out.replace(pos, old.size(), std::to_string(value));
  return out;
}

std::optional<YAML::Node> vehicle_entry(const YAML::Node& root, std::string_view callsign) {
  for (const auto& v : root["vehicles"]) {
    if (v["callsign"] && v["callsign"].as<std::string>() == callsign && v["sysid"]) return v;
  }
  return std::nullopt;
}

}  // namespace

Result<std::string> replace_vehicle_sysid(std::string_view text, std::string_view callsign, uint8_t sysid) {
  try {
    const auto root = YAML::Load(std::string(text));
    const auto entry = vehicle_entry(root, callsign);
    if (!entry) return fail(make_error(ErrorCode::kNotFound, "fleet.yaml has no such drone").with("callsign", std::string(callsign)));
    if (root["gcs"] && root["gcs"]["sysid"].as<int>(0) == sysid) return fail(ErrorCode::kConfig, "fleet.yaml uses this sysid for the GCS");
    for (const auto& v : root["vehicles"]) {
      if (v["sysid"].as<int>(0) == sysid && v["callsign"].as<std::string>("") != callsign) {
        return fail(make_error(ErrorCode::kConfig, "fleet.yaml already uses this sysid").with("by", v["callsign"].as<std::string>("?")));
      }
    }
    auto out = replace_int_scalar(text, (*entry)["sysid"], sysid);
    if (!out) return out;
    const auto back = vehicle_entry(YAML::Load(*out), callsign);
    if (!back || (*back)["sysid"].as<int>(0) != sysid) return fail(ErrorCode::kConfig, "fleet.yaml does not read back after the edit");
    return out;
  } catch (const YAML::Exception& e) {
    return fail(make_error(ErrorCode::kConfig, "fleet.yaml cannot be edited").with("error", e.what()));
  }
}

Result<std::string> replace_gcs_sysid(std::string_view text, uint8_t sysid) {
  try {
    const auto root = YAML::Load(std::string(text));
    if (!root["gcs"] || !root["gcs"]["sysid"]) return fail(ErrorCode::kNotFound, "fleet.yaml does not set gcs.sysid; add it by hand");
    for (const auto& v : root["vehicles"]) {
      if (v["sysid"].as<int>(0) == sysid) {
        return fail(make_error(ErrorCode::kConfig, "fleet.yaml already uses this sysid").with("by", v["callsign"].as<std::string>("?")));
      }
    }
    auto out = replace_int_scalar(text, root["gcs"]["sysid"], sysid);
    if (!out) return out;
    if (YAML::Load(*out)["gcs"]["sysid"].as<int>(0) != sysid) return fail(ErrorCode::kConfig, "fleet.yaml does not read back after the edit");
    return out;
  } catch (const YAML::Exception& e) {
    return fail(make_error(ErrorCode::kConfig, "fleet.yaml cannot be edited").with("error", e.what()));
  }
}

}  // namespace rs
