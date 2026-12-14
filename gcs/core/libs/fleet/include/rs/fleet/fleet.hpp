#pragma once
// Fleet-level view (doc 03 M4): registry of vehicles, health assessment, pre-command guards.
// Guards are pure functions over snapshots so they are trivially unit-testable.

#include <memory>
#include <string>
#include <vector>

#include "rs/common/config.hpp"
#include "rs/vehicle/vehicle.hpp"

namespace rs::fleet {

enum class Health : uint8_t { kOk, kDegraded, kUnusable };
std::string_view to_string(Health h);

struct HealthReport {
  Health level{Health::kUnusable};
  std::vector<std::string> reasons;
};

// Per-vehicle state the guards and failsafes look at.
struct VehicleView {
  const VehicleConfig* config{nullptr};
  vehicle::TelemetrySnapshot telem;
  comms::CompositeLinkState link{comms::CompositeLinkState::kNoLink};
  double link_loss_pct{0};
  double rtt_ms{-1};
  comms::UplinkState uplink{comms::UplinkState::kUnknown};
  bool airborne(const DeconflictionPolicy& p) const { return telem && telem->armed && telem->alt_rel_m > p.airborne_alt_m; }
};

HealthReport assess_health(const VehicleView& v, const HealthPolicy& p, TimePoint now);

// Geofence: inside the polygon with margin and under the altitude ceiling.
Status check_geofence(const geo::LatLon& target, float alt_rel_m, const GeofencePolicy& fence, double margin_m);

// Where a vehicle stands before it takes off: its position is known and inside the fence. Without this, the
// geofence failsafe would send it home the moment it is airborne.
Status check_start_position(const vehicle::Telemetry& t, const GeofencePolicy& fence, double margin_m);

// Deconfliction: `target` for `who` must keep min separation from every other airborne vehicle's current
// position (and from other vehicles' altitude bands when within the horizontal distance).
Status check_deconfliction(const VehicleView& who, const geo::LatLon& target, float alt_rel_m,
                           const std::vector<VehicleView>& others, const DeconflictionPolicy& p);

class FleetRegistry {
 public:
  void add(std::unique_ptr<vehicle::IVehicle> v);
  vehicle::IVehicle* find(std::string_view callsign_or_sysid) const;
  vehicle::IVehicle* find(VehicleId id) const;
  const std::vector<std::unique_ptr<vehicle::IVehicle>>& all() const { return vehicles_; }
  // Resolves "all", "scouts", "delivery", a callsign or a sysid.
  Result<std::vector<vehicle::IVehicle*>> resolve(std::string_view ref) const;
  std::vector<comms::PeerId> peers() const;

  /// @brief Take a vehicle out of the active fleet (runtime removal). The object stays alive in a retired
  /// list, because queued timers and callbacks may still reference it; find/resolve/all no longer see it.
  /// @return false if no active vehicle has this id
  bool retire(VehicleId id);
  /// @brief Bring a retired vehicle back. @return false if none is retired with this id
  bool restore(VehicleId id);
  const vehicle::IVehicle* find_retired(VehicleId id) const;
  /// @brief Put `next` in the place of an active vehicle (its sysid changed). The old object stays alive like a
  /// retired one, but cannot be restored. @return false if no active vehicle has this id
  bool replace(VehicleId id, std::unique_ptr<vehicle::IVehicle> next);

 private:
  std::vector<std::unique_ptr<vehicle::IVehicle>> vehicles_;
  std::vector<std::unique_ptr<vehicle::IVehicle>> retired_;
  std::vector<std::unique_ptr<vehicle::IVehicle>> replaced_;
};

}  // namespace rs::fleet
