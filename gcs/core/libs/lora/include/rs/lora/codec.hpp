#pragma once
/// @file codec.hpp
/// @brief LoraCodec: translates between MAVLink (what the rest of rs_core speaks) and LoRa frames.
///
/// Outgoing (ADR 0004, ADR 0006):
///   COMMAND_LONG DO_SET_MODE  RTL / BRAKE / LAND     ->  CMD RTL / HOLD / LAND
///   COMMAND_LONG DO_PAUSE_CONTINUE  0 / 1           ->  CMD HOLD / RESUME
///   SET_POSITION_TARGET_GLOBAL_INT (relative alt)   ->  GOTO
///   RS_DELIVERY_TASK                                ->  TASK (cruise altitude: the drone's own band)
///   RS_TARGET_ACK                                   ->  TARGET_ACK
/// Everything else fails to encode, so the gateway carries it over IP only.
///
/// Incoming, every drone frame becomes a HEARTBEAT (mode, armed) followed by one more message from the
/// autopilot (compid 1): STATUS_POS/AUX -> RS_VEHICLE_STATUS_COMPACT (merged with the last other half),
/// ACK -> COMMAND_ACK (STATUSTEXT for a GOTO), ALERT -> STATUSTEXT, TASK_STATUS -> RS_DELIVERY_STATUS,
/// REPORT -> RS_TARGET_REPORT. The two get MAVLink seq 2k and 2k+1 for frame seq k, so the gateway's
/// per-sender loss count measures lost LoRa frames.

#include <functional>
#include <optional>

#include "rs/common/geo.hpp"
#include "rs/comms/adapter.hpp"
#include "rs/lora/frames.hpp"

namespace rs::lora {

class LoraCodec final : public comms::IFrameCodec {
 public:
  /// @param origin the fleet mission origin, which drone positions are relative to
  /// @param gcs_sysid target of the synthesized COMMAND_ACK
  /// @param unix_ms wall clock, for the observation time of a target report (now minus its age)
  LoraCodec(geo::LatLon origin, uint8_t gcs_sysid, uint8_t gcs_compid, std::function<int64_t()> unix_ms = {});

  Result<std::vector<uint8_t>> encode(const mavlink_message_t& msg) override;
  void decode(std::span<const uint8_t> bytes, const MessageSink& sink) override;
  bool can_encode(uint32_t msgid) const override;
  uint64_t decode_errors() const override { return decode_errors_; }

 private:
  void emit(mavlink_message_t& m, uint8_t seq, const MessageSink& sink) const;
  void heartbeat(const DroneState& s, const MessageSink& sink) const;
  void compact(const DroneState& s, const MessageSink& sink) const;

  geo::LatLon origin_;
  uint8_t gcs_sysid_;
  uint8_t gcs_compid_;
  std::function<int64_t()> unix_ms_;
  uint8_t next_cmd_id_{0};
  uint64_t decode_errors_{0};
  // Last of each half of the status, merged into one RS_VEHICLE_STATUS_COMPACT.
  std::optional<StatusPos> pos_;
  std::optional<StatusAux> aux_;
};

}  // namespace rs::lora
