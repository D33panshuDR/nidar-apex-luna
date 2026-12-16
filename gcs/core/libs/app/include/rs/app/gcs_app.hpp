#pragma once
// GcsApp: the composition root (doc 02 §3). Builds every module from Config, owns the single executor
// thread, and exposes a small thread-safe surface for the API layer:
//   * call(fn): run fn on the executor and wait (bounded) for its result - commands validate and return ids
//     quickly; outcomes arrive as events, so no API call ever blocks on a vehicle
//   * snapshot(): immutable fleet snapshot rebuilt at 10 Hz (RCU) for telemetry streaming
//   * events(): the thread-safe event bus

#include <atomic>
#include <filesystem>
#include <future>
#include <list>
#include <memory>
#include <thread>

#include "rs/app/commander.hpp"
#include "rs/app/mission_desk.hpp"
#include "rs/app/param_file.hpp"
#include "rs/app/preflight.hpp"
#include "rs/app/route_runner.hpp"
#include "rs/app/signal_map.hpp"
#include "rs/app/sysid_change.hpp"
#include "rs/comms/adapters.hpp"
#include "rs/comms/gateway.hpp"
#include "rs/vehicle/gcs_heartbeat.hpp"

namespace rs::lora {
class LoraHub;
}

namespace asio {
class io_context;
}
namespace rs::mav {
class TlogWriter;
}

namespace rs::app {

struct VehicleRow {
  std::string callsign;
  uint8_t sysid{0};
  VehicleRole role{VehicleRole::kDelivery};
  double band_m{0};
  size_t kit_slots{0};
  vehicle::TelemetrySnapshot telem;
  comms::CompositeLinkState link{comms::CompositeLinkState::kNoLink};
  double loss_pct{0};
  double rtt_ms{-1};
  comms::UplinkState uplink{comms::UplinkState::kUnknown};
  fleet::HealthReport health;
  safety::SafetyAction safety{safety::SafetyAction::kNone};
  double heartbeat_age_s{-1};
};

struct FleetSnapshot {
  int64_t ts_unix_ms{0};
  std::vector<VehicleRow> vehicles;
  MissionState mission{MissionState::kIdle};
};

struct AppOptions {
  Config config;
  std::filesystem::path run_dir;
  std::shared_ptr<ILogger> log;
  std::shared_ptr<LogLevels> levels;
  bool tlog{true};
  std::string bind_host{"0.0.0.0"};
  uint16_t discovery_port{0};  // UDP port where unknown drones are listed (0 = off; 14550 is the usual default)
};

/// A MAVLink system the GCS hears but is not configured for (connection debugging, one-click add).
struct DiscoveredSystem {
  uint8_t sysid{0};
  uint8_t compid{0};
  std::string heard_on;   // "discovery:14550" or "port of D1 (14561)"
  std::string endpoint;   // sender ip:port ("" if unknown)
  uint8_t mav_type{0};
  uint8_t autopilot{0};
  uint64_t messages{0};
  double last_seen_age_s{0};
};

class GcsApp {
 public:
  static Result<std::unique_ptr<GcsApp>> create(AppOptions opts);
  ~GcsApp();

  Status start();
  void stop();
  bool running() const { return running_.load(); }

  template <class F>
  auto call(F&& fn, Duration timeout = std::chrono::seconds(2)) -> Result<std::invoke_result_t<F>> {
    using T = std::invoke_result_t<F>;
    if (!running_) return fail(ErrorCode::kServiceUnavailable, "core is not running");
    auto prom = std::make_shared<std::promise<T>>();
    auto fut = prom->get_future();
    post([prom, fn = std::forward<F>(fn)]() mutable {
      if constexpr (std::is_void_v<T>) {
        fn();
        prom->set_value();
      } else {
        prom->set_value(fn());
      }
    });
    if (fut.wait_for(timeout) != std::future_status::ready) {
      return fail(ErrorCode::kTimeout, "executor did not respond in time");
    }
    if constexpr (std::is_void_v<T>) {
      fut.get();
      return {};
    } else {
      return fut.get();
    }
  }
  void post(std::function<void()> fn);

  const Config& config() const { return opts_.config; }
  EventBus& events() { return *bus_; }
  std::shared_ptr<const FleetSnapshot> snapshot() const { return snapshot_.load(); }
  std::shared_ptr<ILogger> logger() const { return log_; }
  LogLevels& levels() { return *opts_.levels; }
  std::chrono::steady_clock::time_point started_at() const { return started_; }

  // Executor-thread only:
  FleetCommander& commander() { return *commander_; }
  safety::FailsafeSupervisor& failsafe() { return *failsafe_; }
  vehicle::GcsHeartbeat& gcs_heartbeat() { return *heartbeat_; }
  Status inject_fault(std::string_view vehicle, std::string_view transport, comms::FaultConfig f, std::string actor);
  MissionDesk& desk() { return *desk_; }
  RouteRunner& routes() { return *routes_; }
  fleet::FleetRegistry& fleet() { return *fleet_; }
  /// Inbound MAVLink from every vehicle (console `watch`). Subscribe and unsubscribe on the executor only.
  comms::ICommsPipeline& pipeline() { return *gateway_; }

  /// @brief Add a vehicle while running: binds its UDP port, starts telemetry and heartbeats.
  /// A vehicle removed earlier in this run comes back only with the same callsign and port.
  /// @return kInvalidArgument (bad field), kConflict (callsign/sysid/port in use), kLinkDown (port cannot bind)
  Status add_vehicle(VehicleConfig vc, const std::string& actor);
  /// @brief Remove a vehicle while running. Refused while it is armed unless `force`.
  Status remove_vehicle(std::string_view ref, bool force, const std::string& actor);
  /// @brief Use a new geofence from now on, and with `save` also write it to <config>/policy.yaml. Nothing changes
  /// if any step fails. See FleetCommander::set_geofence for the checks.
  Status set_geofence(GeofencePolicy next, bool save, const Actor& a);
  /// @brief What a .param text or, with `preset`, a saved preset of that name would change on a vehicle.
  /// @return the differences and how many parameters were compared; kConflict if the vehicle's list was not read
  Result<std::pair<std::vector<ParamDiff>, size_t>> compare_params(std::string_view ref, const std::string& wanted, bool preset) const;
  /// The vehicle's parameter list as a .param file. @return kConflict if it was not read completely
  Result<std::string> export_params(std::string_view ref) const;
  /// Save that file as <config>/params/<name>.param. @return kConflict if it exists and `overwrite` is false
  Status save_param_preset(std::string_view ref, std::string_view name, bool overwrite, const Actor& a);
  std::vector<std::string> param_presets() const { return list_presets(opts_.config.dir); }
  /// @brief Give a disarmed drone another MAVLink ID: writes the parameter, restarts the autopilot if needed, moves the fleet
  /// entry once the drone is heard with the new ID (see SysidChange). With `save` also edits <config>/fleet.yaml.
  /// The outcome is an OperationResult event ("change_sysid"); SysidChanged reports the move.
  /// @return kInvalidArgument (bad ID), kConflict (ID in use or heard from another drone, drone armed or on a task,
  /// another change running) or the errors of ground_operation
  Result<Accepted> change_sysid(std::string_view ref, uint32_t next, bool save, const Actor& a);
  /// @brief Change this ground station's MAVLink ID in <config>/fleet.yaml and in every connected drone, which accepts
  /// commands and heartbeats only from that ID. rs_core itself uses it after a restart. All drones must be disarmed.
  /// The outcome is an OperationResult event ("change_gcs_sysid"); GcsSysidSaved lists the drones not reached.
  Result<Accepted> change_gcs_sysid(uint32_t next, const Actor& a);
  SignalMap& signal() { return *signal_; }
  /// Everything the connection-debug panel shows for one vehicle (link, adapter, rs_air module, hints).
  Result<nlohmann::json> diagnostics(std::string_view ref) const;
  /// @brief Run the pre-flight checklist for one vehicle. Reads parameters from the autopilot, so `done` is called
  /// (on the executor) after up to the parameter read timeout. Changes nothing on the vehicle.
  void preflight(std::string_view ref, std::function<void(Result<std::vector<PreflightCheck>>)> done);
  /// Systems heard but not in the fleet.
  std::vector<DiscoveredSystem> discovered() const;
  /// The current fleet as fleet.yaml text (also written to <run_dir>/fleet.yaml on every change).
  std::string fleet_yaml() const;
  void clear_faults(std::string actor);
  nlohmann::json dump() const;

 private:
  explicit GcsApp(AppOptions opts);
  Status build();
  void rebuild_snapshot();
  Status bind_vehicle(const VehicleConfig& vc);
  Status build_lora();
  void fleet_changed();
  Status save_geofence(const GeofencePolicy& fence) const;
  Status adopt_sysid(VehicleId old, uint8_t next, bool save, const Actor& a);
  Status save_fleet(const std::function<Result<std::string>(std::string_view)>& change) const;
  void start_discovery();
  void discovery_receive();

  AppOptions opts_;
  std::shared_ptr<ILogger> log_;
  std::unique_ptr<asio::io_context> io_;
  std::unique_ptr<IScheduler> sched_;
  std::unique_ptr<EventBus> bus_;
  std::unique_ptr<persistence::EventStore> store_;
  std::unique_ptr<mav::TlogWriter> tlog_;
  std::unique_ptr<comms::IMessageTap> tap_;
  std::unique_ptr<lora::LoraHub> lora_;  // before gateway_: the gateway owns adapters that point into the hub
  std::unique_ptr<comms::CommsGateway> gateway_;
  std::map<uint8_t, comms::FaultyAdapter*> faulty_;       // IP link of each vehicle, by sysid
  std::map<uint8_t, comms::FaultyAdapter*> lora_faulty_;  // LoRa link of each vehicle, by sysid
  std::unique_ptr<fleet::FleetRegistry> fleet_;
  std::unique_ptr<vehicle::GcsHeartbeat> heartbeat_;
  std::unique_ptr<safety::VehicleSafetyActuator> actuator_;
  std::unique_ptr<safety::FailsafeSupervisor> failsafe_;
  std::unique_ptr<FleetCommander> commander_;
  std::unique_ptr<MissionDesk> desk_;
  std::unique_ptr<RouteRunner> routes_;
  std::unique_ptr<SignalMap> signal_;
  std::unique_ptr<SysidChange> sysid_change_;
  Actor sysid_actor_;        // who runs the current change_sysid, and whether it is to be saved
  bool sysid_save_{false};
  bool gcs_sysid_busy_{false};
  std::list<VehicleConfig> runtime_configs_;  // stable addresses: vehicles hold references to their config
  struct Discovery;
  std::unique_ptr<Discovery> discovery_;
  std::unique_ptr<PeriodicTimer> snapshot_timer_;
  std::atomic<std::shared_ptr<const FleetSnapshot>> snapshot_;
  std::thread executor_;
  std::atomic<bool> running_{false};
  std::chrono::steady_clock::time_point started_{};
};

}  // namespace rs::app
