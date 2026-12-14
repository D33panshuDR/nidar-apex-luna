#pragma once
// Changing MAVLink system IDs. Some ArduPilot versions use a new ID as soon as it is written (and then never confirm the
// write with the old one), others only after a restart. So a drone's change is: write the parameter, restart the
// autopilot unless the new ID is already heard, and move the fleet entry once it is. A drone that was renumbered by
// other means is simply taken over. Executor thread only.

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "rs/common/logger.hpp"
#include "rs/common/scheduler.hpp"
#include "rs/vehicle/vehicle.hpp"

namespace rs::app {

using VehicleFinder = std::function<vehicle::IVehicle*(VehicleId)>;

/// One drone at a time.
class SysidChange {
 public:
  struct Deps {
    IScheduler& sched;
    VehicleFinder find;
    /// An autopilot with ID `next` was heard within the last seconds where the drone `old` is expected.
    std::function<bool(VehicleId old, uint8_t next)> heard;
    /// Move the fleet entry to the new ID.
    std::function<Status(VehicleId old, uint8_t next)> adopt;
    std::shared_ptr<ILogger> log;
  };
  explicit SysidChange(Deps d);

  bool busy() const { return op_ != nullptr; }
  /// @brief Run the change. The fleet entry keeps the old ID unless the drone was heard with the new one.
  /// Must not be called while busy().
  void start(VehicleId old, uint8_t next, std::string actor, vehicle::Done done);

  static constexpr auto kRestartTimeout = std::chrono::seconds(90);
  /// How long after an unconfirmed write the new ID may still turn up.
  static constexpr auto kSwitchTimeout = std::chrono::seconds(5);

 private:
  struct Op {
    VehicleId old;
    uint8_t next{0};
    std::string actor;
    std::string param;
    vehicle::Done done;
    TimePoint deadline{TimePoint::max()};
    Error timeout{};  // reported at the deadline
    std::unique_ptr<PeriodicTimer> poll;
  };
  void write();
  void restart();
  void wait(Duration at_most, Error otherwise);
  void finish(Status st);
  /// Guards callbacks that may arrive after their change has ended.
  auto current() const {
    return [this, alive = std::weak_ptr<bool>(alive_), op = std::weak_ptr<Op>(op_)] { return !alive.expired() && op_ && op.lock() == op_; };
  }

  Deps d_;
  std::shared_ptr<Op> op_;
  std::shared_ptr<bool> alive_ = std::make_shared<bool>(true);
};

/// @brief Find which of `names` the vehicle has. Uses the parameter table if it was read, else asks for all at once.
/// @return through `cb`: the name and its value, or the error of the last read
void find_param(vehicle::IVehicle& v, std::vector<std::string> names, std::function<void(Result<std::pair<std::string, float>>)> cb);

/// @brief Write a new ground-station ID to several drones (MAV_GCS_SYSID, or SYSID_MYGCS before ArduPilot 4.7), one
/// after the other, then call `commit`. If a drone or `commit` fails, the drones already written get their old value back.
void write_gcs_sysid(VehicleFinder find, std::vector<VehicleId> ids, uint8_t next, std::string actor, std::function<Status()> commit,
                     vehicle::Done done);

}  // namespace rs::app
