#pragma once
// Per-vehicle telemetry: decoded from MAVLink on the executor thread, published as an immutable snapshot
// (RCU: readers on any thread get a shared_ptr<const Telemetry>, never a torn struct).

#include <atomic>
#include <memory>
#include <optional>
#include <string>

#include "rs/common/config.hpp"
#include "rs/common/events.hpp"
#include "rs/common/logger.hpp"
#include "rs/comms/pipeline.hpp"

namespace rs::vehicle {

struct Telemetry {
  // Connection
  bool connected{false};
  TimePoint last_heartbeat{};
  uint64_t heartbeats{0};
  uint32_t reboots{0};
  // Heartbeat
  uint32_t custom_mode{0};
  std::string mode{"UNKNOWN"};
  bool armed{false};
  uint8_t system_status{0};
  // Position (GLOBAL_POSITION_INT)
  bool has_position{false};
  double lat_deg{0}, lon_deg{0};
  float alt_rel_m{0}, alt_amsl_m{0};
  float vn_mps{0}, ve_mps{0}, vd_mps{0};
  float heading_deg{0};
  uint32_t time_boot_ms{0};
  // VFR_HUD
  float groundspeed_mps{0}, climb_mps{0};
  // Power
  float battery_v{0};
  int battery_pct{-1};
  // GPS (u-blox, no RTK)
  uint8_t gps_fix{0};
  uint8_t sats{0};
  float hdop{99.f};
  // EKF
  bool ekf_ok{false};
  uint16_t ekf_flags{0};
  // Home
  bool home_set{false};
  double home_lat_deg{0}, home_lon_deg{0};
  float home_alt_amsl_m{0};
  // Misc
  std::string last_statustext;
  uint8_t last_statustext_severity{0};
  uint64_t rx_msgs{0};
};

using TelemetrySnapshot = std::shared_ptr<const Telemetry>;

// Subscribes to one vehicle's messages, keeps Telemetry current, detects connect / loss / reboot, and asks
// the autopilot for the configured stream rates (SET_MESSAGE_INTERVAL) after every (re)connect.
class TelemetryAggregator {
 public:
  TelemetryAggregator(comms::ICommsPipeline& pipe, IScheduler& sched, const VehicleConfig& vc,
                      const TelemetryPolicy& tp, const HealthPolicy& hp, uint8_t gcs_sysid, uint8_t gcs_compid,
                      std::shared_ptr<ILogger> log, IEventSink& events);
  ~TelemetryAggregator();

  TelemetrySnapshot snapshot() const { return snap_.load(); }
  // Mode changes observed in heartbeats; used by mode verification.
  using ModeListener = std::function<void(uint32_t custom_mode, bool armed)>;
  comms::Subscription on_heartbeat(ModeListener l);

  void request_streams();  // public: DevService / rsctl can re-request
  void check();            // 1 Hz housekeeping; public for tests

 private:
  void on_message(const comms::InboundMessage& in);
  void publish();
  void event(std::string type, Severity sev, std::string msg, nlohmann::json details = nlohmann::json::object());

  comms::ICommsPipeline& pipe_;
  IScheduler& sched_;
  const VehicleConfig& vc_;
  const TelemetryPolicy& tp_;
  const HealthPolicy& hp_;
  uint8_t gcs_sysid_, gcs_compid_;
  std::shared_ptr<ILogger> log_;
  IEventSink& events_;
  Telemetry t_;
  std::atomic<TelemetrySnapshot> snap_;
  comms::Subscription sub_;
  std::unique_ptr<PeriodicTimer> timer_;
  std::map<uint64_t, ModeListener> hb_listeners_;
  uint64_t next_listener_{1};
  std::shared_ptr<bool> alive_ = std::make_shared<bool>(true);
  TimePoint streams_requested_{};
  // Last IP telemetry of each kind; RS_VEHICLE_STATUS_COMPACT (LoRa) is used only once these are stale.
  static constexpr Duration kIpStale = std::chrono::seconds(2);
  TimePoint last_position_{};
  TimePoint last_battery_{};
  TimePoint last_gps_{};
};

}  // namespace rs::vehicle
