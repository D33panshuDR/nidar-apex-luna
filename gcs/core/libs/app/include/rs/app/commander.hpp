#pragma once
// FleetCommander (doc 03 M10): the single entry point for operator/dev intents. Executor thread only.
//  * resolves vehicle references ("D1", "11", "all", "scouts", "delivery")
//  * ActionPolicy: in profiles with interventions_need_confirm, non-safety interventions need confirmed=true;
//    safety actions (hold, RTL, land, abort, recall) are always permitted and never need confirmation
//  * pre-command guards: geofence and deconfliction for goto/takeoff (bypass only where the profile allows)
//  * every request is audited (who, what, target, accepted / why not)
//  * returns at once with ids; the outcome arrives as CommandResult events carrying the correlation id

#include <memory>
#include <string>
#include <vector>

#include "rs/app/route_runner.hpp"
#include "rs/common/config.hpp"
#include "rs/fleet/fleet.hpp"
#include "rs/persistence/event_store.hpp"
#include "rs/safety/failsafe.hpp"

namespace rs::app {

struct Actor {
  std::string name{"operator"};
  std::string correlation_id;
  bool confirmed{false};
};

struct Accepted {
  std::string command_id;
  std::string correlation_id;
  std::vector<std::string> sub_command_ids;
};

enum class MissionState : uint8_t { kIdle, kAbortedHold, kRecalling, kLandingAll };
std::string_view to_string(MissionState s);

class FleetCommander {
 public:
  FleetCommander(fleet::FleetRegistry& fleet, const Config& cfg, IScheduler& sched, safety::FailsafeSupervisor* fs,
                 persistence::EventStore* store, std::shared_ptr<ILogger> log, IEventSink& events);

  Result<Accepted> arm(std::string_view vehicle, bool force, const Actor& a);
  Result<Accepted> disarm(std::string_view vehicle, bool force, const Actor& a);
  Result<Accepted> set_mode(std::string_view vehicle, std::string mode, const Actor& a);
  Result<Accepted> takeoff(std::string_view vehicle, float alt_m, const Actor& a);
  Result<Accepted> goto_position(std::string_view vehicle, double lat, double lon, float alt_m, bool bypass, const Actor& a);
  /// @brief Send several vehicles to one point, each to its own slot on a circle around it.
  /// @param vehicles any reference `resolve` accepts ("all", "scouts", "S1,D2", ...)
  /// @param alt_m altitude above home; <= 0 uses each vehicle's own band altitude
  /// @param spacing_m minimum distance between slots (radius = max(spacing, spacing*n/2pi))
  /// @return one Accepted with a shared correlation id; nothing is sent unless every slot passes the guards
  Result<Accepted> goto_group(std::string_view vehicles, double lat, double lon, float alt_m, double spacing_m,
                              bool bypass, const Actor& a);
  /// @brief Fly a route (see RouteRunner). An intervention: needs confirmation where the profile says so.
  /// Fails with kServiceUnavailable if no RouteRunner is attached.
  /// @return the route id; the correlation id of every route event is "route-<id>"
  Result<uint32_t> follow_route(RouteRequest r, const Actor& a);
  /// Route actions (pause/resume/cancel) are safety actions: never need confirmation, always audited.
  Status pause_route(uint32_t id, const Actor& a);
  Status resume_route(uint32_t id, const Actor& a);
  Status cancel_route(uint32_t id, const Actor& a);
  /// Attach the route runner. Movement commands (goto, goto_group, hold, rtl, land, takeoff, set_mode, disarm)
  /// then end the target vehicle's route first, so the operator always wins over a running route.
  void set_routes(RouteRunner* r) { routes_ = r; }

  /// @brief Replace the geofence. Checks confirmation, the fence itself, and that no airborne vehicle would be
  /// outside it (its failsafe would fire at once), then calls `apply`, which stores the fence.
  /// @return kRejectedByPolicy, kInvalidArgument, kConflict (an airborne vehicle) or the error of `apply`
  Status set_geofence(const GeofencePolicy& next, const Actor& a, const std::function<Status()>& apply);
  /// @brief Write the current geofence polygon to one disarmed vehicle's autopilot. Does not change FENCE_* parameters.
  Result<Accepted> upload_geofence(std::string_view vehicle, const Actor& a);

  Result<Accepted> hold(std::string_view vehicle, const Actor& a);
  Result<Accepted> rtl(std::string_view vehicle, const Actor& a);
  Result<Accepted> land(std::string_view vehicle, const Actor& a);
  Result<Accepted> set_servo(std::string_view vehicle, uint8_t ch, uint16_t pwm, const Actor& a);
  Result<Accepted> set_param(std::string_view vehicle, std::string name, float value, const Actor& a);
  void get_param(std::string_view vehicle, std::string name, vehicle::ParamCallback cb);
  Result<Accepted> command_long(std::string_view vehicle, uint16_t cmd, std::array<float, 7> params, const Actor& a);

  Result<Accepted> abort(bool land_all, const Actor& a);
  Result<Accepted> recall_all(const Actor& a);
  MissionState mission_state() const { return mission_; }

  std::vector<fleet::VehicleView> views() const;

 private:
  enum class Kind { kSafety, kIntervention };
  // Shared front half of every request: policy, resolution, audit. Calls fn per vehicle.
  using PerVehicle = std::function<CommandId(vehicle::IVehicle&, const vehicle::CommandContext&)>;
  Result<Accepted> dispatch(std::string_view action, std::string_view target, Kind kind, const Actor& a,
                            const nlohmann::json& params, const PerVehicle& fn);
  Status check_policy(Kind kind, const Actor& a) const;
  void audit(std::string_view action, std::string_view target, const Actor& a, const nlohmann::json& params,
             const Status& result);
  vehicle::Done reporter(std::string op, std::string vehicle, std::string corr);

  fleet::FleetRegistry& fleet_;
  const Config& cfg_;
  IScheduler& sched_;
  safety::FailsafeSupervisor* fs_;
  persistence::EventStore* store_;
  std::shared_ptr<ILogger> log_;
  IEventSink& events_;
  MissionState mission_{MissionState::kIdle};
  RouteRunner* routes_{nullptr};
};

}  // namespace rs::app
