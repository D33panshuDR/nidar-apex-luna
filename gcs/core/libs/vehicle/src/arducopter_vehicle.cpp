#include <cmath>

#include <fmt/format.h>

#include "rs/mavlink/util.hpp"
#include "rs/vehicle/vehicle.hpp"

namespace rs::vehicle {

using namespace std::chrono_literals;

namespace {
constexpr float kForceArmMagic = 21196.f;
std::array<float, 7> p(float a = 0, float b = 0, float c = 0, float d = 0, float e = 0, float f = 0, float g = 0) {
  return {a, b, c, d, e, f, g};
}
}  // namespace

ArduCopterVehicle::ArduCopterVehicle(VehicleDeps d)
    : pipe_(d.pipe), sched_(d.sched), vc_(d.config), pol_(d.policy), gcs_sysid_(d.gcs_sysid), gcs_compid_(d.gcs_compid),
      log_(d.log->child({{"module", "vehicle"}, {"vehicle", d.config.callsign}})), events_(d.events),
      telem_(d.pipe, d.sched, d.config, d.policy.telemetry, d.policy.health, d.gcs_sysid, d.gcs_compid, d.log, d.events),
      cmds_(d.pipe, d.sched, d.config, d.policy.commands, d.gcs_sysid, d.gcs_compid, d.log, d.events),
      params_(d.pipe, d.sched, d.config, d.policy.commands, d.gcs_sysid, d.gcs_compid, d.log, d.events),
      fence_(d.pipe, d.sched, d.config, d.policy.commands, d.gcs_sysid, d.gcs_compid, d.log) {
  hb_sub_ = telem_.on_heartbeat([this](uint32_t mode, bool) { on_heartbeat(mode); });
}

ArduCopterVehicle::~ArduCopterVehicle() {
  *alive_ = false;
  for (auto& [id, w] : mode_waits_) {
    if (w.timer) sched_.cancel(w.timer);
  }
}

comms::CompositeLinkState ArduCopterVehicle::link_state() const { return pipe_.link_state({vc_.id.sysid}); }

Status ArduCopterVehicle::require_connected(std::string_view op) const {
  if (!telem_.snapshot()->connected) {
    return fail(make_error(ErrorCode::kVehicleUnavailable, "vehicle not connected")
                    .with("vehicle", vc_.callsign)
                    .with("op", std::string(op)));
  }
  return ok();
}

CommandContext ArduCopterVehicle::with_correlation(CommandContext ctx, const CommandId& op) const {
  if (ctx.correlation_id.empty()) ctx.correlation_id = op.value;
  return ctx;
}

void ArduCopterVehicle::op_event(const CommandId& op, const CommandContext& ctx, std::string type, std::string msg,
                                 nlohmann::json d) {
  auto e = make_event(std::move(type), Severity::kInfo, std::move(msg));
  e.vehicle = vc_.callsign;
  e.command_id = op.value;
  e.actor = ctx.actor;
  e.correlation_id = ctx.correlation_id;
  e.details = std::move(d);
  events_.publish(std::move(e));
}

void ArduCopterVehicle::run(uint16_t command, std::array<float, 7> params, const CommandContext& ctx, Done done) {
  CommandRequest req{command, params, MAV_COMP_ID_AUTOPILOT1, ctx};
  cmds_.submit(std::move(req), [done = std::move(done)](const CommandOutcome& o) {
    if (done) done(o.status);
  });
}

// Completes `done` exactly once, asynchronously (never re-entrantly inside the caller).
static void post_done(IScheduler& s, Done done, Status st) {
  if (!done) return;
  s.post([done = std::move(done), st = std::move(st)] { done(st); });
}

CommandId ArduCopterVehicle::arm(bool force, CommandContext ctx, Done done) {
  const CommandId op{new_id("op")};
  if (auto st = require_connected("arm"); !st) {
    post_done(sched_, std::move(done), std::move(st));
    return op;
  }
  run(MAV_CMD_COMPONENT_ARM_DISARM, p(1, force ? kForceArmMagic : 0), with_correlation(ctx, op), std::move(done));
  return op;
}

CommandId ArduCopterVehicle::disarm(bool force, CommandContext ctx, Done done) {
  const CommandId op{new_id("op")};
  if (auto st = require_connected("disarm"); !st) {
    post_done(sched_, std::move(done), std::move(st));
    return op;
  }
  const auto t = telem_.snapshot();
  if (!force && t->armed && t->alt_rel_m > 1.0f) {
    post_done(sched_, std::move(done),
              fail(make_error(ErrorCode::kRejectedByPolicy, "refusing to disarm in the air without force")
                       .with("vehicle", vc_.callsign)
                       .with("alt_rel_m", fmt::format("{:.1f}", t->alt_rel_m))));
    return op;
  }
  run(MAV_CMD_COMPONENT_ARM_DISARM, p(0, force ? kForceArmMagic : 0), with_correlation(ctx, op), std::move(done));
  return op;
}

CommandId ArduCopterVehicle::set_mode(std::string mode, CommandContext ctx, Done done) {
  const CommandId op{new_id("op")};
  const auto num = mav::copter_mode_number(mode);
  if (!num) {
    post_done(sched_, std::move(done), fail(make_error(ErrorCode::kInvalidArgument, "unknown ArduCopter mode").with("mode", mode)));
    return op;
  }
  if (auto st = require_connected("set_mode"); !st) {
    post_done(sched_, std::move(done), std::move(st));
    return op;
  }
  set_mode_impl(*num, with_correlation(ctx, op), std::move(done));
  return op;
}

void ArduCopterVehicle::set_mode_impl(uint32_t mode, const CommandContext& ctx, Done done) {
  if (telem_.snapshot()->custom_mode == mode && telem_.snapshot()->heartbeats > 0) {
    post_done(sched_, std::move(done), ok());
    return;
  }
  std::weak_ptr<bool> alive = alive_;
  run(MAV_CMD_DO_SET_MODE, p(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, static_cast<float>(mode)), ctx,
      [this, alive, mode, done = std::move(done)](Status st) mutable {
        if (alive.expired()) return;
        if (!st) {
          if (done) done(std::move(st));
          return;
        }
        if (telem_.snapshot()->custom_mode == mode) {
          if (done) done(ok());
          return;
        }
        // Accepted: wait for a heartbeat that shows the mode (the ACK alone is not proof).
        const uint64_t id = next_wait_++;
        ModeWait w{mode, 0, std::move(done)};
        w.timer = sched_.schedule_after(std::chrono::milliseconds(pol_.commands.mode_verify_ms), [this, alive, id] {
          if (alive.expired()) return;
          auto it = mode_waits_.find(id);
          if (it == mode_waits_.end()) return;
          auto d = std::move(it->second.done);
          const uint32_t want = it->second.mode;
          mode_waits_.erase(it);
          if (d) {
            d(fail(make_error(ErrorCode::kFailed, "mode change accepted but not confirmed by heartbeat")
                       .with("vehicle", vc_.callsign)
                       .with("wanted", mav::copter_mode_name(want))
                       .with("actual", telem_.snapshot()->mode)));
          }
        });
        mode_waits_.emplace(id, std::move(w));
      });
}

void ArduCopterVehicle::on_heartbeat(uint32_t mode) {
  for (auto it = mode_waits_.begin(); it != mode_waits_.end();) {
    if (it->second.mode == mode) {
      if (it->second.timer) sched_.cancel(it->second.timer);
      auto d = std::move(it->second.done);
      it = mode_waits_.erase(it);
      if (d) d(ok());
    } else {
      ++it;
    }
  }
}

CommandId ArduCopterVehicle::takeoff(float alt_rel_m, CommandContext ctx, Done done) {
  const CommandId op{new_id("op")};
  ctx = with_correlation(ctx, op);
  if (auto st = require_connected("takeoff"); !st) {
    post_done(sched_, std::move(done), std::move(st));
    return op;
  }
  if (!std::isfinite(alt_rel_m) || alt_rel_m < 1.0f || alt_rel_m > pol_.geofence.max_alt_m) {
    post_done(sched_, std::move(done),
              fail(make_error(ErrorCode::kInvalidArgument, "takeoff altitude out of range")
                       .with("alt_rel_m", fmt::format("{}", alt_rel_m))
                       .with("max", fmt::format("{}", pol_.geofence.max_alt_m))));
    return op;
  }
  const auto t = telem_.snapshot();
  if (t->armed && t->alt_rel_m > 1.0f) {
    post_done(sched_, std::move(done), fail(make_error(ErrorCode::kConflict, "already airborne").with("vehicle", vc_.callsign)));
    return op;
  }
  op_event(op, ctx, "TakeoffSequence", fmt::format("{} takeoff to {:.1f} m: GUIDED -> arm -> takeoff", vc_.callsign, alt_rel_m),
           {{"alt_rel_m", alt_rel_m}});
  const uint32_t guided = *mav::copter_mode_number("GUIDED");
  std::weak_ptr<bool> alive = alive_;
  auto step3 = [this, alive, alt_rel_m, ctx, done](Status st) mutable {
    if (alive.expired()) return;
    if (!st) {
      if (done) done(fail(make_error(ErrorCode::kFailed, "takeoff: arm step failed").caused_by(st.error())));
      return;
    }
    run(MAV_CMD_NAV_TAKEOFF, p(0, 0, 0, NAN, 0, 0, alt_rel_m), ctx, [done](Status s) mutable {
      if (!done) return;
      if (!s) {
        done(fail(make_error(ErrorCode::kFailed, "takeoff: NAV_TAKEOFF failed").caused_by(s.error())));
      } else {
        done(ok());
      }
    });
  };
  set_mode_impl(guided, ctx, [this, alive, ctx, done, step3 = std::move(step3)](Status st) mutable {
    if (alive.expired()) return;
    if (!st) {
      if (done) done(fail(make_error(ErrorCode::kFailed, "takeoff: GUIDED step failed").caused_by(st.error())));
      return;
    }
    if (telem_.snapshot()->armed) {
      step3(ok());
      return;
    }
    run(MAV_CMD_COMPONENT_ARM_DISARM, p(1), ctx, std::move(step3));
  });
  return op;
}

CommandId ArduCopterVehicle::goto_position(GotoTarget tgt, CommandContext ctx, Done done) {
  const CommandId op{new_id("op")};
  ctx = with_correlation(ctx, op);
  if (auto st = require_connected("goto"); !st) {
    post_done(sched_, std::move(done), std::move(st));
    return op;
  }
  if (!std::isfinite(tgt.lat_deg) || !std::isfinite(tgt.lon_deg) || std::fabs(tgt.lat_deg) > 90 ||
      std::fabs(tgt.lon_deg) > 180 || !std::isfinite(tgt.alt_rel_m) || tgt.alt_rel_m < 1.0f ||
      tgt.alt_rel_m > pol_.geofence.max_alt_m) {
    post_done(sched_, std::move(done), fail(make_error(ErrorCode::kInvalidArgument, "goto target invalid")
                                                .with("lat", fmt::format("{}", tgt.lat_deg))
                                                .with("lon", fmt::format("{}", tgt.lon_deg))
                                                .with("alt_rel_m", fmt::format("{}", tgt.alt_rel_m))));
    return op;
  }
  const auto t = telem_.snapshot();
  if (!t->armed || t->mode != "GUIDED") {
    post_done(sched_, std::move(done), fail(make_error(ErrorCode::kConflict, "goto needs an armed vehicle in GUIDED")
                                                .with("vehicle", vc_.callsign)
                                                .with("mode", t->mode)
                                                .with("armed", t->armed ? "true" : "false")));
    return op;
  }
  mavlink_message_t m;
  constexpr uint16_t kPositionOnly = 0x0FF8;  // ignore velocity, acceleration, yaw, yaw rate
  mavlink_msg_set_position_target_global_int_pack(
      gcs_sysid_, gcs_compid_, &m, 0, vc_.id.sysid, MAV_COMP_ID_AUTOPILOT1,
      MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, kPositionOnly, static_cast<int32_t>(std::lround(tgt.lat_deg * 1e7)),
      static_cast<int32_t>(std::lround(tgt.lon_deg * 1e7)), tgt.alt_rel_m, 0, 0, 0, 0, 0, 0, 0, 0);
  auto r = pipe_.send({vc_.id.sysid}, m, {.cls = comms::MessageClass::kTaskCommand, .correlation_id = ctx.correlation_id});
  if (!r) {
    post_done(sched_, std::move(done), fail(make_error(ErrorCode::kLinkDown, "goto not sent").caused_by(r.error())));
    return op;
  }
  op_event(op, ctx, "GotoSent", fmt::format("{} goto {:.7f},{:.7f} @ {:.1f} m", vc_.callsign, tgt.lat_deg, tgt.lon_deg, tgt.alt_rel_m),
           {{"lat", tgt.lat_deg}, {"lon", tgt.lon_deg}, {"alt_rel_m", tgt.alt_rel_m}});
  post_done(sched_, std::move(done), ok());
  return op;
}

CommandId ArduCopterVehicle::hold(CommandContext ctx, Done done) {
  ctx.priority = Priority::kSafety;
  const auto t = telem_.snapshot();
  if (t->connected && !t->armed) {
    const CommandId op{new_id("op")};
    post_done(sched_, std::move(done), ok());  // on the ground and disarmed: already "holding"
    return op;
  }
  return set_mode("BRAKE", ctx, std::move(done));
}

CommandId ArduCopterVehicle::return_to_launch(CommandContext ctx, Done done) {
  ctx.priority = Priority::kSafety;
  return set_mode("RTL", ctx, std::move(done));
}

CommandId ArduCopterVehicle::land(CommandContext ctx, Done done) {
  ctx.priority = Priority::kSafety;
  return set_mode("LAND", ctx, std::move(done));
}

CommandId ArduCopterVehicle::set_servo(uint8_t channel, uint16_t pwm, CommandContext ctx, Done done) {
  const CommandId op{new_id("op")};
  if (channel < 1 || channel > 16 || pwm < 800 || pwm > 2200) {
    post_done(sched_, std::move(done), fail(make_error(ErrorCode::kInvalidArgument, "servo channel 1-16, pwm 800-2200")
                                                .with("channel", std::to_string(channel))
                                                .with("pwm", std::to_string(pwm))));
    return op;
  }
  if (auto st = require_connected("set_servo"); !st) {
    post_done(sched_, std::move(done), std::move(st));
    return op;
  }
  run(MAV_CMD_DO_SET_SERVO, p(channel, pwm), with_correlation(ctx, op), std::move(done));
  return op;
}

CommandId ArduCopterVehicle::set_home(double lat_deg, double lon_deg, CommandContext ctx, Done done) {
  const CommandId op{new_id("op")};
  const auto refuse = [&](Error e) {
    post_done(sched_, std::move(done), fail(std::move(e)));
    return op;
  };
  if (auto st = require_connected("set_home"); !st) return refuse(std::move(st.error()));
  // ArduPilot reads 0,0 as "use the current position", with the current altitude.
  if (!(std::fabs(lat_deg) <= 90 && std::fabs(lon_deg) <= 180) || (lat_deg == 0 && lon_deg == 0)) {
    return refuse(make_error(ErrorCode::kInvalidArgument, "home position invalid")
                      .with("lat", fmt::format("{}", lat_deg))
                      .with("lon", fmt::format("{}", lon_deg)));
  }
  const auto t = telem_.snapshot();
  if (!t->home_set && t->armed) return refuse(make_error(ErrorCode::kConflict, "the home altitude is not known while flying"));
  if (!t->home_set && !t->has_position) return refuse(make_error(ErrorCode::kConflict, "the drone has no position yet"));
  CommandRequest req{MAV_CMD_DO_SET_HOME, {}, MAV_COMP_ID_AUTOPILOT1, with_correlation(ctx, op),
                     CommandLocation{lat_deg, lon_deg, t->home_set ? t->home_alt_amsl_m : t->alt_amsl_m}};
  cmds_.submit(std::move(req), [done = std::move(done)](const CommandOutcome& o) {
    if (done) done(o.status);
  });
  return op;
}

CommandId ArduCopterVehicle::command_long(CommandRequest req, CommandCallback cb) {
  return cmds_.submit(std::move(req), std::move(cb));
}

void ArduCopterVehicle::get_param(std::string name, ParamCallback cb) { params_.get(std::move(name), std::move(cb)); }

void ArduCopterVehicle::set_param(std::string name, float value, std::string actor, ParamCallback cb) {
  params_.set(std::move(name), value, std::move(cb), std::move(actor));
}

void ArduCopterVehicle::fetch_params(Done done) {
  if (auto st = require_connected("fetch_params"); !st) {
    post_done(sched_, std::move(done), std::move(st));
    return;
  }
  params_.fetch_all(std::move(done));
}

void ArduCopterVehicle::upload_fence(geo::Polygon poly, Done done) {
  if (auto st = require_connected("upload_fence"); !st) {
    post_done(sched_, std::move(done), std::move(st));
    return;
  }
  fence_.upload(std::move(poly), std::move(done));
}

nlohmann::json ArduCopterVehicle::dump() const {
  const auto t = telem_.snapshot();
  return {{"callsign", vc_.callsign},
          {"sysid", vc_.id.sysid},
          {"connected", t->connected},
          {"mode", t->mode},
          {"armed", t->armed},
          {"alt_rel_m", t->alt_rel_m},
          {"reboots", t->reboots},
          {"commands", cmds_.dump()},
          {"params_pending", params_.pending()},
          {"mode_waits", mode_waits_.size()}};
}

}  // namespace rs::vehicle
