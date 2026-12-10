#pragma once
// RouteRunner: waypoint following for one or more vehicles. Executor thread only.
//
// A route is an ordered list of waypoints for one vehicle, usually produced by rs_planning. The runner flies it
// with one GUIDED goto (SET_POSITION_TARGET_GLOBAL_INT) per leg: when the vehicle is inside the acceptance radius
// and has waited the waypoint's hold time, the next goto is sent. Sequencing on the GCS (rather than uploading an
// AUTO mission) keeps every leg behind the same validation, events and operator controls as a manual goto.
//
// A route stops (ABORTED) when the vehicle disarms, leaves GUIDED (pilot, failsafe, RTL/LAND), is removed, misses a
// leg timeout (the runner then sends hold), or when the operator sends another movement command
// (FleetCommander calls cancel_for). Every step is an event with correlation id "route-<id>".

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "rs/common/config.hpp"
#include "rs/common/events.hpp"
#include "rs/common/logger.hpp"
#include "rs/common/scheduler.hpp"
#include "rs/fleet/fleet.hpp"

namespace rs::app {

struct Waypoint {
  double lat_deg{0};
  double lon_deg{0};
  float alt_rel_m{0};  // above home; <= 0 in a request means "the vehicle's band altitude"
  float hold_s{0};     // wait this long at the waypoint before the next leg
};

/// What the vehicle does after the last waypoint.
enum class RouteEnd : uint8_t { kHold = 0, kRtl = 1, kLand = 2 };
enum class RouteState : uint8_t { kActive, kPaused, kDone, kAborted };
std::string_view to_string(RouteEnd e);
std::string_view to_string(RouteState s);

struct RouteRequest {
  std::string vehicle;  // callsign or sysid of exactly one vehicle
  std::vector<Waypoint> waypoints;
  float acceptance_m{2.0f};    // horizontal radius that counts as "reached"
  RouteEnd on_end{RouteEnd::kHold};
  float leg_timeout_s{120.0f}; // a leg that takes longer aborts the route and holds the vehicle
  std::string source;          // free text for the log, e.g. "rs_planning coverage"
  std::string actor{"operator"};
};

struct RouteRow {
  uint32_t id{0};
  std::string vehicle;
  uint8_t sysid{0};
  std::vector<Waypoint> waypoints;  // altitudes resolved (band applied)
  size_t current{0};                // index of the waypoint being flown to; == size() when done
  RouteState state{RouteState::kActive};
  std::string reason;               // why it ended or paused
  RouteEnd on_end{RouteEnd::kHold};
  float acceptance_m{2.0f};
  float leg_timeout_s{120.0f};
  std::string source;
  std::string actor;
  int64_t created_unix_ms{0};
  int64_t updated_unix_ms{0};
  double distance_to_next_m{-1};    // horizontal, from the last telemetry; -1 if unknown
  // Leg bookkeeping (executor time).
  bool leg_sent{false};
  int send_failures{0};
  TimePoint leg_started{};
  TimePoint retry_at{};
  std::optional<TimePoint> arrived_at;
  bool pause_settled{false};  // paused and the hold re-anchored where the vehicle actually stopped
};

class RouteRunner {
 public:
  /// @param fleet resolves vehicles; must outlive the runner
  /// @param cfg geofence and altitude ceiling for waypoint checks; must outlive the runner
  RouteRunner(fleet::FleetRegistry& fleet, IScheduler& sched, const Config& cfg, std::shared_ptr<ILogger> log,
              IEventSink& events);

  /// @brief Start flying a route. Replaces the vehicle's active or paused route, if any.
  /// @return the route id, or kNotFound (vehicle), kInvalidArgument (empty, too long, bad numbers),
  /// kOutsideFence (a waypoint outside the geofence or above the ceiling), kConflict (not armed in GUIDED,
  /// or busy with a delivery task)
  [[nodiscard]] Result<uint32_t> start(RouteRequest r);
  /// @brief Stop and keep the route for resume. Sends a goto to the estimated stopping point, then, once the
  /// vehicle is below kSettledSpeed, one more goto to where it actually stopped, so it never flies back.
  [[nodiscard]] Status pause(uint32_t id, const std::string& actor);
  /// @brief Continue a paused route from its current waypoint.
  [[nodiscard]] Status resume(uint32_t id, const std::string& actor);
  /// @brief End a route. The vehicle stays where the last goto put it (GUIDED); nothing else is sent.
  [[nodiscard]] Status cancel(uint32_t id, const std::string& actor);
  /// End the vehicle's active or paused route because the operator took over (no-op if it has none).
  void cancel_for(VehicleId id, const std::string& why);

  /// Returns the reason a vehicle cannot take a route ("" = free). Set by GcsApp to the delivery desk's check.
  void set_busy_check(std::function<std::string(uint8_t sysid)> fn) { busy_ = std::move(fn); }
  /// The vehicle's active or paused route.
  std::optional<uint32_t> route_of(uint8_t sysid) const;
  const std::map<uint32_t, RouteRow>& routes() const { return routes_; }

  void tick();  // 5 Hz; public for tests

  static constexpr size_t kMaxWaypoints = 500;
  static constexpr size_t kKeepFinished = 100;
  static constexpr int kMaxSendFailures = 5;
  static constexpr double kSettledSpeed = 0.5;  // m/s

 private:
  void send_leg(RouteRow& r, vehicle::IVehicle& v);
  void advance(RouteRow& r, vehicle::IVehicle& v);
  void finish(RouteRow& r, RouteState s, std::string reason, Severity sev);
  void emit(const RouteRow& r, std::string type, Severity sev, std::string msg, nlohmann::json details = {});
  void prune();
  int64_t now_unix_ms() const;

  fleet::FleetRegistry& fleet_;
  IScheduler& sched_;
  const Config& cfg_;
  std::shared_ptr<ILogger> log_;
  IEventSink& events_;
  std::function<std::string(uint8_t)> busy_;
  uint32_t next_id_{1};
  std::map<uint32_t, RouteRow> routes_;
  std::unique_ptr<PeriodicTimer> timer_;
};

}  // namespace rs::app
