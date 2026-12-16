#include "rs/fleet/fleet.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>

#include <fmt/format.h>

namespace rs::fleet {

std::string_view to_string(Health h) {
  switch (h) {
    case Health::kOk: return "OK";
    case Health::kDegraded: return "DEGRADED";
    case Health::kUnusable: return "UNUSABLE";
  }
  return "?";
}

HealthReport assess_health(const VehicleView& v, const HealthPolicy& p, TimePoint now) {
  HealthReport r{Health::kOk, {}};
  auto worse = [&](Health h, std::string why) {
    r.level = std::max(r.level, h);
    r.reasons.push_back(std::move(why));
  };
  if (!v.telem || !v.telem->connected) {
    worse(Health::kUnusable, "not connected");
    return r;
  }
  const auto& t = *v.telem;
  const double hb_age = std::chrono::duration<double>(now - t.last_heartbeat).count();
  if (hb_age > p.lost_after_s(v.link == comms::CompositeLinkState::kLoraOnly)) worse(Health::kUnusable, fmt::format("heartbeat {:.1f}s old", hb_age));
  if (t.gps_fix < 3) worse(Health::kUnusable, fmt::format("no 3D fix (fix={})", t.gps_fix));
  if (t.sats < p.min_sats) worse(Health::kDegraded, fmt::format("{} sats < {}", t.sats, p.min_sats));
  if (t.hdop > p.max_hdop) worse(Health::kDegraded, fmt::format("hdop {:.2f} > {:.2f}", t.hdop, p.max_hdop));
  if (!t.ekf_ok) worse(Health::kUnusable, "EKF not OK");
  if (t.battery_pct >= 0 && t.battery_pct < p.min_battery_pct) {
    worse(Health::kDegraded, fmt::format("battery {}% < {:.0f}%", t.battery_pct, p.min_battery_pct));
  }
  if (!t.home_set) worse(Health::kDegraded, "home not set");
  switch (v.link) {
    case comms::CompositeLinkState::kNoLink: worse(Health::kUnusable, "no link"); break;
    case comms::CompositeLinkState::kIpDegraded: worse(Health::kDegraded, "link degraded"); break;
    case comms::CompositeLinkState::kLoraOnly: worse(Health::kDegraded, "LoRa only"); break;
    default: break;
  }
  if (v.uplink == comms::UplinkState::kBlocked) worse(Health::kUnusable, "commands not reaching the drone");
  return r;
}

Status check_geofence(const geo::LatLon& target, float alt_rel_m, const GeofencePolicy& fence, double margin_m) {
  if (alt_rel_m > fence.max_alt_m) {
    return fail(make_error(ErrorCode::kOutsideFence, "target above the altitude ceiling")
                    .with("alt_rel_m", fmt::format("{:.1f}", alt_rel_m))
                    .with("max_alt_m", fmt::format("{:.1f}", fence.max_alt_m)));
  }
  if (fence.polygon.vertices.size() < 3) return ok();  // no polygon configured
  if (!geo::contains(fence.polygon, target)) {
    return fail(make_error(ErrorCode::kOutsideFence, "target outside the geofence")
                    .with("lat", fmt::format("{:.7f}", target.lat_deg))
                    .with("lon", fmt::format("{:.7f}", target.lon_deg)));
  }
  const double d = geo::distance_to_boundary_m(fence.polygon, target);
  if (d < margin_m) {
    return fail(make_error(ErrorCode::kOutsideFence, "target too close to the geofence")
                    .with("distance_m", fmt::format("{:.1f}", d))
                    .with("margin_m", fmt::format("{:.1f}", margin_m)));
  }
  return ok();
}

Status check_start_position(const vehicle::Telemetry& t, const GeofencePolicy& fence, double margin_m) {
  if (fence.polygon.empty()) return ok();
  if (!t.has_position) return fail(make_error(ErrorCode::kOutsideFence, "position unknown, cannot check it against the geofence"));
  const geo::LatLon here{t.lat_deg, t.lon_deg};
  const double d = geo::distance_to_boundary_m(fence.polygon, here);
  if (!geo::contains(fence.polygon, here)) {
    return fail(make_error(ErrorCode::kOutsideFence, "the drone is outside the geofence; set the fence for this field")
                    .with("distance_m", fmt::format("{:.0f}", d)));
  }
  if (d < margin_m) {
    return fail(make_error(ErrorCode::kOutsideFence, "the drone is too close to the geofence edge")
                    .with("distance_m", fmt::format("{:.1f}", d))
                    .with("margin_m", fmt::format("{:.1f}", margin_m)));
  }
  return ok();
}

Status check_deconfliction(const VehicleView& who, const geo::LatLon& target, float alt_rel_m,
                           const std::vector<VehicleView>& others, const DeconflictionPolicy& p) {
  for (const auto& o : others) {
    if (!o.config || !who.config || o.config->id == who.config->id) continue;
    if (!o.telem || !o.telem->has_position || !o.airborne(p)) continue;
    const geo::LatLon pos{o.telem->lat_deg, o.telem->lon_deg};
    const double horiz = geo::distance_m(pos, target);
    const double vert = std::fabs(static_cast<double>(o.telem->alt_rel_m) - alt_rel_m);
    if (horiz < p.min_horizontal_m && vert < p.min_vertical_m) {
      return fail(make_error(ErrorCode::kRejectedByPolicy, "target conflicts with another airborne vehicle")
                      .with("other", o.config->callsign)
                      .with("horizontal_m", fmt::format("{:.1f}", horiz))
                      .with("vertical_m", fmt::format("{:.1f}", vert)));
    }
  }
  return ok();
}

void FleetRegistry::add(std::unique_ptr<vehicle::IVehicle> v) { vehicles_.push_back(std::move(v)); }

vehicle::IVehicle* FleetRegistry::find(std::string_view ref) const {
  for (const auto& v : vehicles_) {
    std::string a(ref), b(v->config().callsign);
    std::transform(a.begin(), a.end(), a.begin(), ::toupper);
    std::transform(b.begin(), b.end(), b.begin(), ::toupper);
    if (a == b) return v.get();
  }
  int n = 0;
  const auto [ptr, ec] = std::from_chars(ref.data(), ref.data() + ref.size(), n);
  if (ec == std::errc{} && ptr == ref.data() + ref.size() && n > 0 && n < 256) {
    return find(VehicleId{static_cast<uint8_t>(n)});
  }
  return nullptr;
}

vehicle::IVehicle* FleetRegistry::find(VehicleId id) const {
  for (const auto& v : vehicles_) {
    if (v->config().id == id) return v.get();
  }
  return nullptr;
}

Result<std::vector<vehicle::IVehicle*>> FleetRegistry::resolve(std::string_view ref) const {
  std::vector<vehicle::IVehicle*> out;
  if (ref == "all" || ref == "ALL" || ref == "scouts" || ref == "delivery") {
    for (const auto& v : vehicles_) {
      const auto role = v->config().role;
      if (ref == "scouts" && role != VehicleRole::kScout) continue;
      if (ref == "delivery" && role != VehicleRole::kDelivery) continue;
      out.push_back(v.get());
    }
    return out;
  }
  if (ref.find(',') != std::string_view::npos) {
    // "S1,D2,11": every item must resolve to one vehicle; duplicates collapse.
    size_t start = 0;
    while (start <= ref.size()) {
      const size_t end = std::min(ref.find(',', start), ref.size());
      std::string_view item = ref.substr(start, end - start);
      while (!item.empty() && item.front() == ' ') item.remove_prefix(1);
      while (!item.empty() && item.back() == ' ') item.remove_suffix(1);
      if (!item.empty()) {
        auto* v = find(item);
        if (!v) return fail(make_error(ErrorCode::kNotFound, "unknown vehicle").with("vehicle", std::string(item)));
        if (std::find(out.begin(), out.end(), v) == out.end()) out.push_back(v);
      }
      start = end + 1;
    }
    if (out.empty()) return fail(make_error(ErrorCode::kInvalidArgument, "empty vehicle list"));
    return out;
  }
  if (auto* v = find(ref)) return std::vector<vehicle::IVehicle*>{v};
  return fail(make_error(ErrorCode::kNotFound, "unknown vehicle").with("vehicle", std::string(ref)));
}

bool FleetRegistry::retire(VehicleId id) {
  auto it = std::find_if(vehicles_.begin(), vehicles_.end(), [&](const auto& v) { return v->config().id == id; });
  if (it == vehicles_.end()) return false;
  retired_.push_back(std::move(*it));
  vehicles_.erase(it);
  return true;
}

bool FleetRegistry::restore(VehicleId id) {
  auto it = std::find_if(retired_.begin(), retired_.end(), [&](const auto& v) { return v->config().id == id; });
  if (it == retired_.end()) return false;
  vehicles_.push_back(std::move(*it));
  retired_.erase(it);
  return true;
}

bool FleetRegistry::replace(VehicleId id, std::unique_ptr<vehicle::IVehicle> next) {
  auto it = std::find_if(vehicles_.begin(), vehicles_.end(), [&](const auto& v) { return v->config().id == id; });
  if (it == vehicles_.end()) return false;
  it->swap(next);
  replaced_.push_back(std::move(next));
  return true;
}

const vehicle::IVehicle* FleetRegistry::find_retired(VehicleId id) const {
  for (const auto& v : retired_) {
    if (v->config().id == id) return v.get();
  }
  return nullptr;
}

std::vector<comms::PeerId> FleetRegistry::peers() const {
  std::vector<comms::PeerId> r;
  for (const auto& v : vehicles_) r.push_back({v->config().id.sysid});
  return r;
}

}  // namespace rs::fleet
