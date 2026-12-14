#include "rs/vehicle/fence_service.hpp"

#include <cmath>

#include <fmt/format.h>

namespace rs::vehicle {

FenceService::FenceService(comms::ICommsPipeline& pipe, IScheduler& sched, const VehicleConfig& vc,
                           const CommandPolicy& pol, uint8_t gcs_sysid, uint8_t gcs_compid, std::shared_ptr<ILogger> log)
    : pipe_(pipe), sched_(sched), vc_(vc), pol_(pol), gcs_sysid_(gcs_sysid), gcs_compid_(gcs_compid),
      log_(log->child({{"module", "fence"}, {"vehicle", vc.callsign}})) {
  sub_ = pipe_.subscribe({.sysid = vc_.id.sysid,
                          .msgids = {MAVLINK_MSG_ID_MISSION_REQUEST, MAVLINK_MSG_ID_MISSION_REQUEST_INT, MAVLINK_MSG_ID_MISSION_ACK}},
                         [this](const comms::InboundMessage& in) { on_message(in); });
}

FenceService::~FenceService() {
  *alive_ = false;
  if (op_ && op_->timer) sched_.cancel(op_->timer);
}

void FenceService::upload(geo::Polygon poly, Done done) {
  if (op_) {
    done(fail(ErrorCode::kConflict, "a geofence upload is already running"));
    return;
  }
  if (poly.empty()) {
    done(fail(ErrorCode::kInvalidArgument, "no geofence to upload"));
    return;
  }
  op_ = Op{std::move(poly), std::move(done)};
  if (auto st = send_count(); !st && st.error().code == ErrorCode::kNoRoute) {
    finish(fail(make_error(ErrorCode::kNoRoute, "the geofence upload needs a healthy IP link").caused_by(st.error())));
    return;
  }
  arm_timer();
}

Status FenceService::send_count() {
  mavlink_message_t m;
  mavlink_msg_mission_count_pack(gcs_sysid_, gcs_compid_, &m, vc_.id.sysid, 1,
                                 static_cast<uint16_t>(op_->poly.vertices.size()), MAV_MISSION_TYPE_FENCE);
  auto r = pipe_.send({vc_.id.sysid}, m, {.cls = comms::MessageClass::kConfig});
  if (!r) return fail(std::move(r.error()));
  return ok();
}

void FenceService::send_item(uint16_t seq) {
  const auto& v = op_->poly.vertices[seq];
  mavlink_message_t m;
  mavlink_msg_mission_item_int_pack(gcs_sysid_, gcs_compid_, &m, vc_.id.sysid, 1, seq, MAV_FRAME_GLOBAL,
                                    MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION, 0, 1,
                                    static_cast<float>(op_->poly.vertices.size()), 0, 0, 0,
                                    static_cast<int32_t>(std::lround(v.lat_deg * 1e7)),
                                    static_cast<int32_t>(std::lround(v.lon_deg * 1e7)), 0, MAV_MISSION_TYPE_FENCE);
  (void)pipe_.send({vc_.id.sysid}, m, {.cls = comms::MessageClass::kConfig});  // a lost packet is a timeout
}

void FenceService::arm_timer() {
  if (op_->timer) sched_.cancel(op_->timer);
  std::weak_ptr<bool> alive = alive_;
  op_->timer = sched_.schedule_after(std::chrono::milliseconds(pol_.ack_timeout_ms), [this, alive] {
    if (!alive.expired()) on_timeout();
  });
}

void FenceService::on_timeout() {
  if (!op_) return;
  op_->timer = 0;
  if (++op_->silent > pol_.max_retries) {
    finish(fail(make_error(ErrorCode::kTimeout, "the autopilot stopped answering the geofence upload")
                    .with("vehicle", vc_.callsign)
                    .with("sent", op_->last_seq ? std::to_string(*op_->last_seq + 1) : "0")));
    return;
  }
  if (op_->last_seq) send_item(*op_->last_seq);
  else (void)send_count();  // like any lost packet, the next timeout handles a failure
  arm_timer();
}

void FenceService::on_message(const comms::InboundMessage& in) {
  if (!op_) return;
  const auto request = [this](uint8_t target, uint8_t type, uint16_t seq) {
    if (target != gcs_sysid_ || type != MAV_MISSION_TYPE_FENCE || seq >= op_->poly.vertices.size()) return;
    op_->silent = 0;
    op_->last_seq = seq;
    send_item(seq);
    arm_timer();
  };
  if (in.msg.msgid == MAVLINK_MSG_ID_MISSION_ACK) {
    mavlink_mission_ack_t a;
    mavlink_msg_mission_ack_decode(&in.msg, &a);
    if (a.target_system != gcs_sysid_ || a.mission_type != MAV_MISSION_TYPE_FENCE) return;
    if (a.type != MAV_MISSION_ACCEPTED) {
      finish(fail(make_error(ErrorCode::kDenied, "the autopilot refused the geofence").with("mission_result", std::to_string(a.type))));
    } else if (op_->last_seq && *op_->last_seq + 1u == op_->poly.vertices.size()) {
      finish(ok());
    }  // else: a late ACK of something older
  } else if (in.msg.msgid == MAVLINK_MSG_ID_MISSION_REQUEST_INT) {
    mavlink_mission_request_int_t r;
    mavlink_msg_mission_request_int_decode(&in.msg, &r);
    request(r.target_system, r.mission_type, r.seq);
  } else {
    mavlink_mission_request_t r;
    mavlink_msg_mission_request_decode(&in.msg, &r);
    request(r.target_system, r.mission_type, r.seq);
  }
}

void FenceService::finish(Status st) {
  if (op_->timer) sched_.cancel(op_->timer);
  auto done = std::move(op_->done);
  op_.reset();
  if (st) log_->info("geofence uploaded", {});
  else log_->warn("geofence upload failed", {{"error", st.error().describe()}});
  done(std::move(st));
}

}  // namespace rs::vehicle
