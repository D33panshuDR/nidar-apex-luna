#pragma once
// GCS-side failsafes (doc 05). The autopilot keeps its own failsafes (FS_GCS, FS_BATT, FENCE, EKF); these
// are the GCS's second line, evaluated at `eval_hz` on the executor.
//  * IFailsafeRule: one condition -> a requested SafetyAction (pure, testable)
//  * FailsafeSupervisor: monotonic per vehicle (NONE < HOLD < RTL < LAND): it only escalates, each level
//    is commanded once, and it resets only when the vehicle is disarmed or an operator clears it.
//  * Dev injections (InjectFailsafe) override telemetry inputs for a limited time; they flow through the
//    same rules, so the real code path is exercised.

#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "rs/common/config.hpp"
#include "rs/common/events.hpp"
#include "rs/fleet/fleet.hpp"

namespace rs::safety {

enum class SafetyAction : uint8_t { kNone = 0, kHold = 1, kRtl = 2, kLand = 3 };
std::string_view to_string(SafetyAction a);

enum class InjectedFailsafe : uint8_t { kBatteryLow, kBatteryCritical, kGeofenceBreach, kGpsLoss };
std::string_view to_string(InjectedFailsafe f);

struct Trigger {
  SafetyAction action{SafetyAction::kNone};
  std::string rule;
  std::string reason;
};

// What a rule sees: the vehicle view with dev overrides already applied.
struct RuleInput {
  fleet::VehicleView view;
  bool airborne{false};
  TimePoint now{};
};

class IFailsafeRule {
 public:
  virtual ~IFailsafeRule() = default;
  virtual std::string_view name() const = 0;
  virtual std::optional<Trigger> evaluate(const RuleInput& in) = 0;
};

std::unique_ptr<IFailsafeRule> make_battery_rule(const FailsafePolicy& p);
std::unique_ptr<IFailsafeRule> make_geofence_rule(const GeofencePolicy& fence, const FailsafePolicy& p);
std::unique_ptr<IFailsafeRule> make_gps_rule(const HealthPolicy& p);
// Link loss: the GCS can't command a vehicle it can't reach; this rule only alerts (action NONE) and
// documents that the on-board FS_GCS takes over. It still produces an event.
std::unique_ptr<IFailsafeRule> make_link_loss_rule(double alert_after_s);

// Executes the action on the vehicle (abstracted for tests).
class ISafetyActuator {
 public:
  virtual ~ISafetyActuator() = default;
  virtual void execute(vehicle::IVehicle& v, SafetyAction a, const std::string& reason) = 0;
};

class VehicleSafetyActuator final : public ISafetyActuator {
 public:
  void execute(vehicle::IVehicle& v, SafetyAction a, const std::string& reason) override;
};

class FailsafeSupervisor {
 public:
  FailsafeSupervisor(const fleet::FleetRegistry& fleet, comms::ICommsPipeline& pipe, IScheduler& sched,
                     const PolicyConfig& pol, ISafetyActuator& act, std::shared_ptr<ILogger> log, IEventSink& events);
  void add_rule(std::unique_ptr<IFailsafeRule> r) { rules_.push_back(std::move(r)); }
  void start();  // begins periodic evaluation
  void evaluate();  // one pass; public for tests

  Status inject(std::string_view vehicle, InjectedFailsafe f, Duration duration, std::string actor);
  Status clear(std::string_view vehicle, std::string actor);  // "all" allowed; also resets the level
  SafetyAction level(VehicleId id) const;
  void set_enabled(bool e) { enabled_ = e; }
  nlohmann::json dump() const;

 private:
  struct Injection {
    InjectedFailsafe kind;
    TimePoint until;
  };
  struct State {
    SafetyAction level{SafetyAction::kNone};
    std::string last_rule;
    std::vector<Injection> injections;
    std::map<std::string, bool> alerted;  // rule -> currently raised (for NONE-action alerts)
  };
  RuleInput make_input(vehicle::IVehicle& v, State& st, TimePoint now) const;

  const fleet::FleetRegistry& fleet_;
  comms::ICommsPipeline& pipe_;
  IScheduler& sched_;
  const PolicyConfig& pol_;
  ISafetyActuator& act_;
  std::shared_ptr<ILogger> log_;
  IEventSink& events_;
  std::vector<std::unique_ptr<IFailsafeRule>> rules_;
  std::map<uint8_t, State> state_;
  std::unique_ptr<PeriodicTimer> timer_;
  bool enabled_{true};
};

}  // namespace rs::safety
