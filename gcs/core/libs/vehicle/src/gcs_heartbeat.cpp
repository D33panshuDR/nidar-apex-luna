#include "rs/vehicle/gcs_heartbeat.hpp"

namespace rs::vehicle {

GcsHeartbeat::GcsHeartbeat(comms::ICommsPipeline& pipe, IScheduler& sched, std::vector<comms::PeerId> peers,
                           double hz, uint8_t gcs_sysid, uint8_t gcs_compid, std::shared_ptr<ILogger> log)
    : pipe_(pipe), peers_(std::move(peers)), sysid_(gcs_sysid), compid_(gcs_compid),
      log_(log->child({{"module", "gcs_heartbeat"}})) {
  const auto period = std::chrono::duration_cast<Duration>(std::chrono::duration<double>(1.0 / (hz > 0 ? hz : 1.0)));
  timer_ = std::make_unique<PeriodicTimer>(sched, period, [this] { tick(); });
}

void GcsHeartbeat::set_suppressed(bool s) {
  suppressed_ = s;
  if (s) {
    log_->warn("GCS heartbeat SUPPRESSED (dev fault injection): vehicles will enter their GCS failsafe");
  } else {
    log_->info("GCS heartbeat resumed");
  }
}

void GcsHeartbeat::tick() {
  if (suppressed_) return;
  mavlink_message_t m;
  mavlink_msg_heartbeat_pack(sysid_, compid_, &m, MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID, 0, 0, MAV_STATE_ACTIVE);
  for (const auto& p : peers_) {
    (void)pipe_.send(p, m, {.cls = comms::MessageClass::kStatus});  // best effort, every second
  }
}

}  // namespace rs::vehicle
