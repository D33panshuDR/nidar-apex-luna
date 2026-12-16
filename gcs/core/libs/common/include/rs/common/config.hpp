#pragma once
// Configuration model (doc 02 §7): config/fleet.yaml, config/policy.yaml, config/profiles/<name>.yaml.
// load_config() validates everything and reports *all* problems in one Error, not just the first.

#include <cstdint>
#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "rs/common/error.hpp"
#include "rs/common/geo.hpp"
#include "rs/common/types.hpp"

namespace rs {

struct KitSlotConfig {
  uint8_t slot{0};
  uint8_t servo_channel{0};
  uint16_t release_pwm{1900};
  uint16_t locked_pwm{1100};
};

struct VehicleConfig {
  std::string callsign;
  VehicleId id;
  VehicleRole role{VehicleRole::kDelivery};
  uint16_t udp_port{0};          // GCS-side port for this vehicle's IP link
  std::string udp_remote;        // optional fixed "host:port"; empty = learn from first datagram
  double band_m{0};
  int pad_row{0};
  int pad_col{0};
  std::vector<KitSlotConfig> kits;
  std::optional<int> lora_slot;  // LoRa time slot; empty = index in the fleet sorted by sysid (FleetConfig::lora_slot)
};

struct FleetConfig {
  geo::LatLon origin;
  double origin_alt_amsl_m{0};
  uint8_t gcs_sysid{255};
  uint8_t gcs_compid{190};
  geo::LatLon pad_center;
  double pad_cell_m{1.22};
  std::vector<VehicleConfig> vehicles;

  const VehicleConfig* find(std::string_view callsign_or_sysid) const;
  const VehicleConfig* find(VehicleId id) const;
  /// LoRa slot of `vc`: its `lora_slot`, else its index among `vehicles` sorted by sysid (rs_air uses the same rule).
  int lora_slot(const VehicleConfig& vc) const;
  // Home position of a pad cell (row 0 = north, col 0 = west, (1,1) = centre).
  geo::LatLon pad_cell_position(int row, int col) const;
};

struct CommsPolicy {
  double heartbeat_hz{1.0};
  double link_down_after_s{3.0};
  double link_up_after_s{2.0};
  double recovering_hold_s{5.0};
  double degraded_loss_pct{20.0};
  double recover_loss_pct{5.0};
  double degraded_rtt_ms{1000.0};
  double loss_window_s{5.0};
  double timesync_period_s{1.0};
  double uplink_timeout_s{5.0};
  double queue_ttl_s{5.0};
  double lora_link_down_after_s{12.0};  // LoRa transport DOWN after this silence (policy.yaml lora.link_down_after_s)
};

struct CommandPolicy {
  int ack_timeout_ms{1500};
  int max_retries{3};
  int temp_rejected_backoff_ms{500};
  int mode_verify_ms{2500};
  size_t queue_limit{64};
};

struct TelemetryPolicy {
  std::map<std::string, double> rates_hz;  // MAVLink message name -> Hz
};

struct HealthPolicy {
  double max_hdop{1.5};
  int min_sats{6};
  double min_battery_pct{30.0};
  double vehicle_lost_s{3.0};
  double vehicle_lost_lora_s{12.0};  // while LoRa is the only link: heartbeats come once per LoRa cycle
  double lost_after_s(bool lora_only) const { return lora_only ? vehicle_lost_lora_s : vehicle_lost_s; }
};

struct FailsafePolicy {
  bool enabled{true};
  double eval_hz{10.0};
  double low_battery_pct{25.0};
  double critical_battery_pct{15.0};
  double fence_margin_m{3.0};
};

struct DeconflictionPolicy {
  double min_horizontal_m{5.0};
  double min_vertical_m{3.0};
  double airborne_alt_m{1.0};
};

struct GeofencePolicy {
  geo::Polygon polygon;
  double max_alt_m{60.0};
};

// LoRa backup link (ADR 0004, ADR 0005; docs/reference/protocol.md section 3). policy.yaml `lora:`.
struct LoraPolicy {
  bool enabled{false};
  std::string device;                  // serial port of the GCS module (ROOT), or "sim:<base_port>" for SITL
  std::string key_env{"RS_LORA_KEY"};  // env var holding the hex link key (at least 16 bytes)
  int slot_ms{400};                    // one drone frame per slot: a 20-byte frame takes ~290 ms at SF8/BW125
  int window_ms{1200};                 // after the beacon: GCS commands (window_ms / slot_ms - 1 of them)
  double resync_s{10.0};               // silence after which a sender's frame counter is trusted again
  std::map<std::string, std::string> module;  // tarang settings applied at start: data_rate, channel, pan_id, power
};

struct PolicyConfig {
  CommsPolicy comms;
  CommandPolicy commands;
  TelemetryPolicy telemetry;
  HealthPolicy health;
  FailsafePolicy failsafe;
  DeconflictionPolicy deconfliction;
  GeofencePolicy geofence;
  LoraPolicy lora;
};

struct ProfileConfig {
  std::string name;
  bool dev_service{false};
  bool interventions_need_confirm{true};
  std::string grpc_listen{"127.0.0.1:50051"};
  bool grpc_reflection{false};
  std::string log_level{"info"};
};

struct Config {
  FleetConfig fleet;
  PolicyConfig policy;
  ProfileConfig profile;
  std::filesystem::path dir;
};

Result<Config> load_config(const std::filesystem::path& dir, std::string_view profile);

/// @brief Checks a geofence entered at runtime: 3 to kMaxFenceVertices corners in range, edges that do not cross,
/// ceiling in (0, 120] m.
/// @return kInvalidArgument naming the problem
Status validate_geofence(const GeofencePolicy& fence);
inline constexpr size_t kMaxFenceVertices = 70;

/// @brief Returns the text of a policy.yaml with its `geofence` section replaced (or appended if it has none).
/// Everything outside that section, comments included, stays byte for byte.
/// @return kConfig if the result would not read back as the same fence
Result<std::string> replace_geofence(std::string_view policy_yaml, const GeofencePolicy& fence);

/// @brief Returns the text of a fleet.yaml with one vehicle's `sysid` changed; every other byte stays.
/// @return kNotFound if the file has no such callsign, kConfig if the new ID is already used in the file or the
/// result would not read back
Result<std::string> replace_vehicle_sysid(std::string_view fleet_yaml, std::string_view callsign, uint8_t sysid);

/// Same for `gcs.sysid`. @return kNotFound if the file does not set it
Result<std::string> replace_gcs_sysid(std::string_view fleet_yaml, uint8_t sysid);

}  // namespace rs
