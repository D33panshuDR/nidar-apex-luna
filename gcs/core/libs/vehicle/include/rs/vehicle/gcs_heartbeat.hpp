#pragma once
// Sends the GCS HEARTBEAT to every vehicle (class C4). ArduPilot's FS_GCS failsafe triggers when these stop,
// so this must keep running whatever the UI or mission layer is doing.

#include <memory>
#include <vector>

#include "rs/common/logger.hpp"
#include "rs/comms/pipeline.hpp"

namespace rs::vehicle {

class GcsHeartbeat {
 public:
  GcsHeartbeat(comms::ICommsPipeline& pipe, IScheduler& sched, std::vector<comms::PeerId> peers, double hz,
               uint8_t gcs_sysid, uint8_t gcs_compid, std::shared_ptr<ILogger> log);
  void tick();
  /// Replace the vehicles that receive the heartbeat (runtime add/remove).
  void set_peers(std::vector<comms::PeerId> peers) { peers_ = std::move(peers); }
  // Dev: suppress heartbeats to test the vehicle's GCS failsafe (FS_GCS). Logged loudly.
  void set_suppressed(bool s);
  bool suppressed() const { return suppressed_; }

 private:
  comms::ICommsPipeline& pipe_;
  std::vector<comms::PeerId> peers_;
  uint8_t sysid_, compid_;
  std::shared_ptr<ILogger> log_;
  bool suppressed_{false};
  std::unique_ptr<PeriodicTimer> timer_;
};

}  // namespace rs::vehicle
