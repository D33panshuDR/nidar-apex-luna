#pragma once
// IVehicle: what the rest of the GCS may ask of one drone (doc 03 M3). Asynchronous: every operation returns
// immediately with an operation id and completes via `Done` on the executor thread. Autopilot specifics
// (ArduCopter mode numbers, command encodings) stay behind this interface.

#include <functional>
#include <memory>
#include <string>

#include "rs/common/config.hpp"
#include "rs/common/types.hpp"
#include "rs/comms/types.hpp"
#include "rs/vehicle/command_service.hpp"
#include "rs/vehicle/fence_service.hpp"
#include "rs/vehicle/param_service.hpp"
#include "rs/vehicle/telemetry.hpp"

namespace rs::vehicle {

using Done = std::function<void(Status)>;

struct GotoTarget {
  double lat_deg{0};
  double lon_deg{0};
  float alt_rel_m{0};  // above home
};

class IVehicle {
 public:
  virtual ~IVehicle() = default;
  virtual const VehicleConfig& config() const = 0;
  virtual TelemetrySnapshot telemetry() const = 0;
  virtual comms::CompositeLinkState link_state() const = 0;

  virtual CommandId arm(bool force, CommandContext ctx, Done done) = 0;
  virtual CommandId disarm(bool force, CommandContext ctx, Done done) = 0;
  virtual CommandId set_mode(std::string mode, CommandContext ctx, Done done) = 0;
  // GUIDED -> arm -> NAV_TAKEOFF. Completes when the takeoff command is accepted.
  virtual CommandId takeoff(float alt_rel_m, CommandContext ctx, Done done) = 0;
  virtual CommandId goto_position(GotoTarget target, CommandContext ctx, Done done) = 0;
  virtual CommandId hold(CommandContext ctx, Done done) = 0;
  virtual CommandId return_to_launch(CommandContext ctx, Done done) = 0;
  virtual CommandId land(CommandContext ctx, Done done) = 0;
  virtual CommandId set_servo(uint8_t channel, uint16_t pwm, CommandContext ctx, Done done) = 0;
  /// Move home (RTL and failsafe destination) horizontally. Keeps the home altitude; without a home yet, uses the
  /// vehicle's own altitude, which is only right on the ground: kConflict if it is armed then.
  virtual CommandId set_home(double lat_deg, double lon_deg, CommandContext ctx, Done done) = 0;
  // Dev: raw COMMAND_LONG through the same reliable path.
  virtual CommandId command_long(CommandRequest req, CommandCallback cb) = 0;
  virtual void get_param(std::string name, ParamCallback cb) = 0;
  virtual void set_param(std::string name, float value, std::string actor, ParamCallback cb) = 0;
  /// Read every parameter into params(). See ParamService::fetch_all.
  virtual void fetch_params(Done done) = 0;
  virtual const ParamTable& params() const = 0;
  /// Replace the geofence stored on the autopilot (not the FENCE_* parameters). See FenceService::upload.
  virtual void upload_fence(geo::Polygon poly, Done done) = 0;
  virtual void request_streams() = 0;
  virtual nlohmann::json dump() const = 0;
};

// Everything a vehicle needs from the outside world (composition root fills this in).
struct VehicleDeps {
  comms::ICommsPipeline& pipe;
  IScheduler& sched;
  const VehicleConfig& config;
  const PolicyConfig& policy;
  uint8_t gcs_sysid;
  uint8_t gcs_compid;
  std::shared_ptr<ILogger> log;
  IEventSink& events;
};

class ArduCopterVehicle final : public IVehicle {
 public:
  explicit ArduCopterVehicle(VehicleDeps deps);
  ~ArduCopterVehicle() override;

  const VehicleConfig& config() const override { return vc_; }
  TelemetrySnapshot telemetry() const override { return telem_.snapshot(); }
  comms::CompositeLinkState link_state() const override;

  CommandId arm(bool force, CommandContext ctx, Done done) override;
  CommandId disarm(bool force, CommandContext ctx, Done done) override;
  CommandId set_mode(std::string mode, CommandContext ctx, Done done) override;
  CommandId takeoff(float alt_rel_m, CommandContext ctx, Done done) override;
  CommandId goto_position(GotoTarget target, CommandContext ctx, Done done) override;
  CommandId hold(CommandContext ctx, Done done) override;
  CommandId return_to_launch(CommandContext ctx, Done done) override;
  CommandId land(CommandContext ctx, Done done) override;
  CommandId set_servo(uint8_t channel, uint16_t pwm, CommandContext ctx, Done done) override;
  CommandId set_home(double lat_deg, double lon_deg, CommandContext ctx, Done done) override;
  CommandId command_long(CommandRequest req, CommandCallback cb) override;
  void get_param(std::string name, ParamCallback cb) override;
  void set_param(std::string name, float value, std::string actor, ParamCallback cb) override;
  void fetch_params(Done done) override;
  const ParamTable& params() const override { return params_.table(); }
  void upload_fence(geo::Polygon poly, Done done) override;
  void request_streams() override { telem_.request_streams(); }
  nlohmann::json dump() const override;

  CommandService& commands() { return cmds_; }

 private:
  struct ModeWait {
    uint32_t mode{0};
    TimerId timer{0};
    Done done;
  };
  // Runs `cmd` and maps the outcome to Status for `done`.
  void run(uint16_t command, std::array<float, 7> params, const CommandContext& ctx, Done done);
  void set_mode_impl(uint32_t mode, const CommandContext& ctx, Done done);
  void on_heartbeat(uint32_t mode);
  Status require_connected(std::string_view op) const;
  CommandContext with_correlation(CommandContext ctx, const CommandId& op) const;
  void op_event(const CommandId& op, const CommandContext& ctx, std::string type, std::string msg, nlohmann::json d);

  comms::ICommsPipeline& pipe_;
  IScheduler& sched_;
  const VehicleConfig& vc_;
  const PolicyConfig& pol_;
  uint8_t gcs_sysid_, gcs_compid_;
  std::shared_ptr<ILogger> log_;
  IEventSink& events_;
  TelemetryAggregator telem_;
  CommandService cmds_;
  ParamService params_;
  FenceService fence_;
  std::map<uint64_t, ModeWait> mode_waits_;
  uint64_t next_wait_{1};
  comms::Subscription hb_sub_;
  std::shared_ptr<bool> alive_ = std::make_shared<bool>(true);
};

}  // namespace rs::vehicle
