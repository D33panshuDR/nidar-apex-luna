#include "rs/lora/codec.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>

#include <fmt/format.h>

#include "rs/mavlink/util.hpp"

namespace rs::lora {
namespace {

constexpr uint8_t kAutopilot = MAV_COMP_ID_AUTOPILOT1;
constexpr uint32_t kModeRtl = 6;
constexpr uint32_t kModeLand = 9;
constexpr uint32_t kModeBrake = 17;
constexpr uint8_t kCompactArmed = 1U << 0U;
constexpr uint8_t kCompactIpUp = 1U << 2U;
constexpr uint8_t kCompactLoraUp = 1U << 3U;

std::optional<Cmd> command_of(const mavlink_command_long_t& c) {
  if (c.command == MAV_CMD_DO_SET_MODE) {
    switch (static_cast<uint32_t>(std::lround(c.param2))) {
      case kModeRtl: return Cmd::kRtl;
      case kModeBrake: return Cmd::kHold;
      case kModeLand: return Cmd::kLand;
      default: return std::nullopt;
    }
  }
  if (c.command == MAV_CMD_DO_PAUSE_CONTINUE) return c.param1 < 0.5F ? Cmd::kHold : Cmd::kResume;
  return std::nullopt;
}

uint8_t mav_result(CmdResult r) {
  switch (r) {
    case CmdResult::kOk: return MAV_RESULT_ACCEPTED;
    case CmdResult::kUnsupported: return MAV_RESULT_UNSUPPORTED;
    case CmdResult::kFailed:
    case CmdResult::kNoFc: return MAV_RESULT_FAILED;
  }
  return MAV_RESULT_FAILED;
}

std::string alert_text(const Alert& a) {
  switch (static_cast<AlertCode>(a.code)) {
    case AlertCode::kFcFailsafe: return fmt::format("LoRa: FC failsafe, now {}", mav::copter_mode_name(a.arg));
    case AlertCode::kBatteryLow: return fmt::format("LoRa: battery low {}%", a.arg);
    case AlertCode::kFcLost: return "LoRa: companion lost the flight controller";
  }
  return fmt::format("LoRa: alert {} ({})", a.code, a.arg);
}

std::unexpected<Error> too_big(std::string_view what, uint32_t v) {
  return fail(make_error(ErrorCode::kInvalidArgument, "does not fit a LoRa frame (at most 65535)").with(std::string(what), std::to_string(v)));
}

void put_text(std::array<char, 50>& text, const std::string& s) {
  std::copy_n(s.begin(), std::min(s.size(), text.size()), text.begin());
}

}  // namespace

LoraCodec::LoraCodec(geo::LatLon origin, uint8_t gcs_sysid, uint8_t gcs_compid, std::function<int64_t()> unix_ms)
    : origin_(origin), gcs_sysid_(gcs_sysid), gcs_compid_(gcs_compid), unix_ms_(std::move(unix_ms)) {
  if (!unix_ms_) {
    unix_ms_ = [] {
      return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
    };
  }
}

bool LoraCodec::can_encode(uint32_t msgid) const {
  return msgid == MAVLINK_MSG_ID_COMMAND_LONG || msgid == MAVLINK_MSG_ID_SET_POSITION_TARGET_GLOBAL_INT ||
         msgid == MAVLINK_MSG_ID_RS_DELIVERY_TASK || msgid == MAVLINK_MSG_ID_RS_TARGET_ACK;
}

Result<std::vector<uint8_t>> LoraCodec::encode(const mavlink_message_t& msg) {
  // seq is a placeholder in every GCS frame: the hub stamps its own frame counter when the window opens.
  switch (msg.msgid) {
    case MAVLINK_MSG_ID_COMMAND_LONG: break;
    case MAVLINK_MSG_ID_SET_POSITION_TARGET_GLOBAL_INT: {
      mavlink_set_position_target_global_int_t p;
      mavlink_msg_set_position_target_global_int_decode(&msg, &p);
      if (p.coordinate_frame != MAV_FRAME_GLOBAL_RELATIVE_ALT_INT && p.coordinate_frame != MAV_FRAME_GLOBAL_RELATIVE_ALT) {
        return fail(make_error(ErrorCode::kNotImplemented, "only goto with altitude above home is carried over LoRa"));
      }
      const auto en = geo::to_enu(origin_, {p.lat_int / 1e7, p.lon_int / 1e7});
      return lora::encode(Goto{0, p.target_system, ++next_cmd_id_, en.e, en.n, p.alt});
    }
    case MAVLINK_MSG_ID_RS_DELIVERY_TASK: {
      mavlink_rs_delivery_task_t t;
      mavlink_msg_rs_delivery_task_decode(&msg, &t);
      if (t.task_id > 0xFFFF) return too_big("task_id", t.task_id);
      const auto en = geo::to_enu(origin_, {t.lat / 1e7, t.lon / 1e7});
      return lora::encode(Task{0, t.target_system, t.action == 1, static_cast<uint16_t>(t.task_id), t.target_id, en.e, en.n,
                               t.drop_alt_dm / 10.0, t.expiry_s});
    }
    case MAVLINK_MSG_ID_RS_TARGET_ACK: {
      mavlink_rs_target_ack_t a;
      mavlink_msg_rs_target_ack_decode(&msg, &a);
      if (a.report_seq > 0xFFFF) return too_big("report_seq", a.report_seq);
      return lora::encode(TargetAck{0, a.target_system, static_cast<uint16_t>(a.report_seq), a.target_id, a.state, a.reason});
    }
    default:
      return fail(make_error(ErrorCode::kNotImplemented, "not carried over LoRa").with("msg", mav::msg_name(msg.msgid)));
  }
  mavlink_command_long_t c;
  mavlink_msg_command_long_decode(&msg, &c);
  const auto cmd = command_of(c);
  if (!cmd) {
    return fail(make_error(ErrorCode::kNotImplemented, "only RTL, HOLD (BRAKE), LAND and RESUME are carried over LoRa")
                    .with("command", std::to_string(c.command)));
  }
  return lora::encode(Command{0, c.target_system, *cmd, ++next_cmd_id_});
}

void LoraCodec::emit(mavlink_message_t& m, uint8_t seq, const MessageSink& sink) const {
  // Re-finalise with the wanted seq so the checksum (and any tlog) stays valid.
  const mavlink_msg_entry_t* e = mavlink_get_msg_entry(m.msgid);
  mavlink_status_t st{};
  st.current_tx_seq = seq;
  mavlink_finalize_message_buffer(&m, m.sysid, m.compid, &st, e->min_msg_len, m.len, e->crc_extra);
  sink(m);
}

void LoraCodec::heartbeat(const DroneState& s, const MessageSink& sink) const {
  const bool armed = (s.flags & drone_flags::kArmed) != 0;
  mavlink_message_t m;
  mavlink_msg_heartbeat_pack(s.sysid, kAutopilot, &m, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_ARDUPILOTMEGA,
                             static_cast<uint8_t>(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (armed ? MAV_MODE_FLAG_SAFETY_ARMED : 0)),
                             s.mode, armed ? MAV_STATE_ACTIVE : MAV_STATE_STANDBY);
  emit(m, static_cast<uint8_t>(s.seq * 2U), sink);
}

void LoraCodec::compact(const DroneState& s, const MessageSink& sink) const {
  int32_t lat = 0;  // 0,0 = no position (as ArduPilot reports before a GPS fix)
  int32_t lon = 0;
  if (pos_ && pos_->east_m && pos_->north_m) {
    const auto ll = geo::offset(origin_, *pos_->east_m, *pos_->north_m);
    lat = static_cast<int32_t>(std::lround(ll.lat_deg * 1e7));
    lon = static_cast<int32_t>(std::lround(ll.lon_deg * 1e7));
  }
  int16_t alt_dm = std::numeric_limits<int16_t>::min();  // unknown
  uint16_t hdop_cm = UINT16_MAX;
  uint8_t fix = 0;
  uint8_t kits = 0;
  uint8_t phase = 0;
  if (aux_) {
    if (aux_->alt_m) alt_dm = static_cast<int16_t>(std::lround(*aux_->alt_m * 10));
    if (aux_->hdop) hdop_cm = static_cast<uint16_t>(std::lround(*aux_->hdop * 100));
    fix = aux_->gps_fix;
    kits = aux_->kits;
    phase = aux_->phase;
  }
  const auto& battery = (pos_ && pos_->state.seq == s.seq) ? pos_->battery_pct : (aux_ ? aux_->battery_pct : std::nullopt);
  uint8_t flags = kCompactLoraUp;
  if (s.flags & drone_flags::kArmed) flags |= kCompactArmed;
  if (s.flags & drone_flags::kIpOk) flags |= kCompactIpUp;
  mavlink_message_t m;
  mavlink_msg_rs_vehicle_status_compact_pack(s.sysid, kAutopilot, &m, lat, lon, alt_dm, hdop_cm, s.mode, flags,
                                             battery.value_or(UINT8_MAX), fix, kits, phase);
  emit(m, static_cast<uint8_t>(s.seq * 2U + 1U), sink);
}

void LoraCodec::decode(std::span<const uint8_t> bytes, const MessageSink& sink) {
  auto f = lora::decode(bytes);
  if (!f) {
    ++decode_errors_;
    return;
  }
  std::visit(
      [&](const auto& x) {
        using T = std::decay_t<decltype(x)>;
        if constexpr (std::is_same_v<T, Beacon> || std::is_same_v<T, Command> || std::is_same_v<T, Goto> ||
                      std::is_same_v<T, Task> || std::is_same_v<T, TargetAck>) {
          ++decode_errors_;  // a GCS frame: the hub filters these, so this is a bug or a second GCS
        } else {
          heartbeat(x.state, sink);
          if constexpr (std::is_same_v<T, StatusPos>) {
            pos_ = x;
            compact(x.state, sink);
          } else if constexpr (std::is_same_v<T, StatusAux>) {
            aux_ = x;
            compact(x.state, sink);
          } else if constexpr (std::is_same_v<T, Ack>) {
            mavlink_message_t m;
            if (x.cmd == Cmd::kGoto) {  // goto has no COMMAND_LONG to answer: tell the operator instead
              std::array<char, 50> text{};
              put_text(text, x.result == CmdResult::kOk ? "LoRa: goto accepted"
                                                        : fmt::format("LoRa: goto refused ({})", x.result == CmdResult::kNoFc ? "no FC" : "not GUIDED and armed, or FC refused"));
              mavlink_msg_statustext_pack(x.state.sysid, kAutopilot, &m, x.result == CmdResult::kOk ? MAV_SEVERITY_INFO : MAV_SEVERITY_WARNING,
                                          text.data(), 0, 0);
              emit(m, static_cast<uint8_t>(x.state.seq * 2U + 1U), sink);
              return;
            }
            const uint16_t cmd = x.cmd == Cmd::kResume ? MAV_CMD_DO_PAUSE_CONTINUE : MAV_CMD_DO_SET_MODE;
            mavlink_msg_command_ack_pack(x.state.sysid, kAutopilot, &m, cmd, mav_result(x.result), 0, 0, gcs_sysid_, gcs_compid_);
            emit(m, static_cast<uint8_t>(x.state.seq * 2U + 1U), sink);
          } else if constexpr (std::is_same_v<T, TaskStatus>) {
            mavlink_message_t m;
            mavlink_msg_rs_delivery_status_pack(x.state.sysid, kAutopilot, &m, x.task_id, x.phase, x.kits, x.reason);
            emit(m, static_cast<uint8_t>(x.state.seq * 2U + 1U), sink);
          } else if constexpr (std::is_same_v<T, Report>) {
            mavlink_message_t m;
            const auto ll = geo::from_enu(origin_, {x.east_m, x.north_m, 0});
            const int64_t observed_ms = unix_ms_() - static_cast<int64_t>(x.age_s) * 1000;
            mavlink_msg_rs_target_report_pack(x.state.sysid, kAutopilot, &m, static_cast<uint64_t>(observed_ms) * 1000U,
                                              static_cast<int32_t>(std::lround(ll.lat_deg * 1e7)),
                                              static_cast<int32_t>(std::lround(ll.lon_deg * 1e7)), x.report_seq,
                                              static_cast<uint16_t>(std::lround(x.sigma_m * 100)), x.confidence,
                                              x.multiplicity, 0, x.track_id, x.n_obs);
            emit(m, static_cast<uint8_t>(x.state.seq * 2U + 1U), sink);
          } else {
            static_assert(std::is_same_v<T, Alert>);
            mavlink_message_t m;
            std::array<char, 50> text{};  // the packer copies all 50 bytes, so never pass a shorter buffer
            put_text(text, alert_text(x));
            mavlink_msg_statustext_pack(x.state.sysid, kAutopilot, &m, MAV_SEVERITY_WARNING, text.data(), 0, 0);
            emit(m, static_cast<uint8_t>(x.state.seq * 2U + 1U), sink);
          }
        }
      },
      *f);
}

}  // namespace rs::lora
