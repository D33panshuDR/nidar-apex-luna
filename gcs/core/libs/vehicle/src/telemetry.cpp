#include "rs/vehicle/telemetry.hpp"

#include <cmath>

#include <fmt/format.h>

#include "rs/mavlink/util.hpp"

namespace rs::vehicle {

using namespace std::chrono_literals;

TelemetryAggregator::TelemetryAggregator(comms::ICommsPipeline& pipe, IScheduler& sched, const VehicleConfig& vc,
                                         const TelemetryPolicy& tp, const HealthPolicy& hp, uint8_t gcs_sysid,
                                         uint8_t gcs_compid, std::shared_ptr<ILogger> log, IEventSink& events)
    : pipe_(pipe), sched_(sched), vc_(vc), tp_(tp), hp_(hp), gcs_sysid_(gcs_sysid), gcs_compid_(gcs_compid),
      log_(log->child({{"module", "telemetry"}, {"vehicle", vc.callsign}})), events_(events) {
  snap_.store(std::make_shared<const Telemetry>(t_));
  sub_ = pipe_.subscribe({.sysid = vc_.id.sysid, .msgids = {}}, [this](const comms::InboundMessage& in) { on_message(in); });
  timer_ = std::make_unique<PeriodicTimer>(sched_, 1s, [this] { check(); });
}

TelemetryAggregator::~TelemetryAggregator() { *alive_ = false; }

comms::Subscription TelemetryAggregator::on_heartbeat(ModeListener l) {
  const uint64_t id = next_listener_++;
  hb_listeners_.emplace(id, std::move(l));
  std::weak_ptr<bool> alive = alive_;
  return comms::Subscription([this, alive, id] {
    if (!alive.expired()) hb_listeners_.erase(id);
  });
}

void TelemetryAggregator::event(std::string type, Severity sev, std::string msg, nlohmann::json details) {
  auto e = make_event(std::move(type), sev, std::move(msg));
  e.vehicle = vc_.callsign;
  e.details = std::move(details);
  events_.publish(std::move(e));
}

void TelemetryAggregator::publish() { snap_.store(std::make_shared<const Telemetry>(t_)); }

void TelemetryAggregator::on_message(const comms::InboundMessage& in) {
  const mavlink_message_t& m = in.msg;
  if (m.compid != MAV_COMP_ID_AUTOPILOT1) {
    return;  // companion computer, camera, gimbal: not the flight controller
  }
  ++t_.rx_msgs;
  switch (m.msgid) {
    case MAVLINK_MSG_ID_HEARTBEAT: {
      mavlink_heartbeat_t hb;
      mavlink_msg_heartbeat_decode(&m, &hb);
      if (hb.type == MAV_TYPE_GCS) break;
      t_.last_heartbeat = in.rx_time;
      ++t_.heartbeats;
      const bool armed = (hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
      if (!t_.connected) {
        t_.connected = true;
        event("VehicleConnected", Severity::kInfo, fmt::format("{} connected", vc_.callsign),
              {{"mode", mav::copter_mode_name(hb.custom_mode)}, {"armed", armed}});
        log_->info("vehicle connected", {{"mode", mav::copter_mode_name(hb.custom_mode)}});
        request_streams();
      }
      if (t_.heartbeats > 1 && hb.custom_mode != t_.custom_mode) {
        event("ModeChanged", Severity::kInfo,
              fmt::format("{} mode {} -> {}", vc_.callsign, t_.mode, mav::copter_mode_name(hb.custom_mode)),
              {{"from", t_.mode}, {"to", mav::copter_mode_name(hb.custom_mode)}});
      }
      if (t_.heartbeats > 1 && armed != t_.armed) {
        event(armed ? "Armed" : "Disarmed", Severity::kInfo, fmt::format("{} {}", vc_.callsign, armed ? "armed" : "disarmed"));
      }
      t_.custom_mode = hb.custom_mode;
      t_.mode = mav::copter_mode_name(hb.custom_mode);
      t_.armed = armed;
      t_.system_status = hb.system_status;
      publish();
      for (const auto& [id, fn] : std::map<uint64_t, ModeListener>(hb_listeners_)) fn(hb.custom_mode, armed);
      return;
    }
    case MAVLINK_MSG_ID_RS_VEHICLE_STATUS_COMPACT: {
      // The LoRa codec's coarse status (2 m, 0.5 m steps): only fills in what the IP telemetry no longer provides.
      mavlink_rs_vehicle_status_compact_t c;
      mavlink_msg_rs_vehicle_status_compact_decode(&m, &c);
      const TimePoint now = in.rx_time;
      if (now - last_position_ > kIpStale && !(c.lat == 0 && c.lon == 0)) {
        t_.has_position = true;
        t_.lat_deg = c.lat / 1e7;
        t_.lon_deg = c.lon / 1e7;
        if (c.alt_rel_dm != INT16_MIN) t_.alt_rel_m = static_cast<float>(c.alt_rel_dm) / 10.f;
      }
      if (now - last_battery_ > kIpStale && c.battery_pct != UINT8_MAX) t_.battery_pct = c.battery_pct;
      if (now - last_gps_ > kIpStale) {
        t_.gps_fix = c.gps_fix;
        if (c.hdop_cm != UINT16_MAX) t_.hdop = c.hdop_cm / 100.f;
      }
      break;
    }
    case MAVLINK_MSG_ID_GLOBAL_POSITION_INT: {
      last_position_ = in.rx_time;
      mavlink_global_position_int_t p;
      mavlink_msg_global_position_int_decode(&m, &p);
      // Reboot: boot time jumps backwards by more than a few seconds.
      if (t_.time_boot_ms > 10000 && p.time_boot_ms + 5000 < t_.time_boot_ms) {
        ++t_.reboots;
        t_.home_set = false;
        event("VehicleRebooted", Severity::kError, fmt::format("{} autopilot rebooted", vc_.callsign),
              {{"prev_boot_ms", t_.time_boot_ms}, {"boot_ms", p.time_boot_ms}});
        request_streams();
      }
      t_.time_boot_ms = p.time_boot_ms;
      t_.has_position = true;
      t_.lat_deg = p.lat / 1e7;
      t_.lon_deg = p.lon / 1e7;
      t_.alt_amsl_m = static_cast<float>(p.alt) / 1000.f;
      t_.alt_rel_m = static_cast<float>(p.relative_alt) / 1000.f;
      t_.vn_mps = p.vx / 100.f;
      t_.ve_mps = p.vy / 100.f;
      t_.vd_mps = p.vz / 100.f;
      if (p.hdg != UINT16_MAX) t_.heading_deg = p.hdg / 100.f;
      break;
    }
    case MAVLINK_MSG_ID_VFR_HUD: {
      mavlink_vfr_hud_t v;
      mavlink_msg_vfr_hud_decode(&m, &v);
      t_.groundspeed_mps = v.groundspeed;
      t_.climb_mps = v.climb;
      break;
    }
    case MAVLINK_MSG_ID_SYS_STATUS: {
      last_battery_ = in.rx_time;
      mavlink_sys_status_t s;
      mavlink_msg_sys_status_decode(&m, &s);
      if (s.voltage_battery != UINT16_MAX) t_.battery_v = s.voltage_battery / 1000.f;
      t_.battery_pct = s.battery_remaining;
      break;
    }
    case MAVLINK_MSG_ID_BATTERY_STATUS: {
      mavlink_battery_status_t b;
      mavlink_msg_battery_status_decode(&m, &b);
      if (b.id == 0 && b.battery_remaining >= 0) t_.battery_pct = b.battery_remaining;
      break;
    }
    case MAVLINK_MSG_ID_GPS_RAW_INT: {
      last_gps_ = in.rx_time;
      mavlink_gps_raw_int_t g;
      mavlink_msg_gps_raw_int_decode(&m, &g);
      t_.gps_fix = g.fix_type;
      t_.sats = g.satellites_visible == UINT8_MAX ? 0 : g.satellites_visible;
      t_.hdop = g.eph == UINT16_MAX ? 99.f : g.eph / 100.f;
      break;
    }
    case MAVLINK_MSG_ID_EKF_STATUS_REPORT: {
      mavlink_ekf_status_report_t e;
      mavlink_msg_ekf_status_report_decode(&m, &e);
      t_.ekf_flags = e.flags;
      constexpr uint16_t kNeed = EKF_ATTITUDE | EKF_VELOCITY_HORIZ | EKF_POS_HORIZ_ABS | EKF_POS_VERT_ABS;
      const bool ok = (e.flags & kNeed) == kNeed && (e.flags & EKF_UNINITIALIZED) == 0;
      if (ok != t_.ekf_ok && t_.has_position) {
        event("EkfStatus", ok ? Severity::kInfo : Severity::kWarn,
              fmt::format("{} EKF {}", vc_.callsign, ok ? "OK" : "not OK"), {{"flags", static_cast<int>(e.flags)}});
      }
      t_.ekf_ok = ok;
      break;
    }
    case MAVLINK_MSG_ID_HOME_POSITION: {
      mavlink_home_position_t h;
      mavlink_msg_home_position_decode(&m, &h);
      const bool first = !t_.home_set;
      t_.home_set = true;
      t_.home_lat_deg = h.latitude / 1e7;
      t_.home_lon_deg = h.longitude / 1e7;
      t_.home_alt_amsl_m = static_cast<float>(h.altitude) / 1000.f;
      if (first) {
        event("HomeSet", Severity::kInfo, fmt::format("{} home set", vc_.callsign),
              {{"lat", t_.home_lat_deg}, {"lon", t_.home_lon_deg}});
      }
      break;
    }
    case MAVLINK_MSG_ID_STATUSTEXT: {
      mavlink_statustext_t s;
      mavlink_msg_statustext_decode(&m, &s);
      std::string text(s.text, strnlen(s.text, sizeof(s.text)));
      t_.last_statustext = text;
      t_.last_statustext_severity = s.severity;
      const Severity sev = s.severity <= MAV_SEVERITY_ERROR ? Severity::kError
                           : s.severity <= MAV_SEVERITY_WARNING ? Severity::kWarn
                                                                 : Severity::kInfo;
      event("StatusText", sev, fmt::format("{}: {}", vc_.callsign, text), {{"mav_severity", s.severity}});
      break;
    }
    default: return;  // nothing changed in the snapshot
  }
  publish();
}

void TelemetryAggregator::check() {
  const TimePoint now = sched_.now();
  if (t_.connected) {
    const double age = std::chrono::duration<double>(now - t_.last_heartbeat).count();
    if (age > hp_.lost_after_s(pipe_.link_state({vc_.id.sysid}) == comms::CompositeLinkState::kLoraOnly)) {
      t_.connected = false;
      publish();
      event("VehicleLost", Severity::kError, fmt::format("{} lost: no heartbeat for {:.1f} s", vc_.callsign, age),
            {{"heartbeat_age_s", age}});
      log_->error("vehicle lost", {{"heartbeat_age_s", fmt::format("{:.1f}", age)}});
    } else if (!t_.has_position && now - streams_requested_ > 5s) {
      request_streams();  // stream request lost or ignored: ask again
    }
  }
}

void TelemetryAggregator::request_streams() {
  streams_requested_ = sched_.now();
  for (const auto& [name, hz] : tp_.rates_hz) {
    const auto id = mav::msg_id(name);
    if (!id) {
      log_->warn("unknown telemetry message in policy", {{"message", name}});
      continue;
    }
    const float interval_us = hz > 0 ? static_cast<float>(1e6 / hz) : -1.f;
    mavlink_message_t m;
    mavlink_msg_command_long_pack(gcs_sysid_, gcs_compid_, &m, vc_.id.sysid, MAV_COMP_ID_AUTOPILOT1,
                                  MAV_CMD_SET_MESSAGE_INTERVAL, 0, static_cast<float>(*id), interval_us, 0, 0, 0, 0, 0);
    auto r = pipe_.send({vc_.id.sysid}, m, {.cls = comms::MessageClass::kTelemetry});
    if (!r) log_->debug("stream request not sent", {{"message", name}, {"error", r.error().describe()}});
  }
  log_->debug("stream rates requested", {{"count", std::to_string(tp_.rates_hz.size())}});
}

}  // namespace rs::vehicle
