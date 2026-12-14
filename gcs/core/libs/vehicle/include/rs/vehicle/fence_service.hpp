#pragma once
// FenceService: writes an inclusion polygon to the autopilot with the MAVLink mission protocol
// (MISSION_COUNT -> MISSION_REQUEST(_INT) per corner -> MISSION_ACK, all with mission_type FENCE).
// One upload at a time. It replaces the fence stored on the autopilot and leaves the FENCE_* parameters alone.

#include <functional>
#include <memory>
#include <optional>

#include "rs/common/config.hpp"
#include "rs/common/events.hpp"
#include "rs/common/logger.hpp"
#include "rs/comms/pipeline.hpp"

namespace rs::vehicle {

class FenceService {
 public:
  using Done = std::function<void(Status)>;

  FenceService(comms::ICommsPipeline& pipe, IScheduler& sched, const VehicleConfig& vc, const CommandPolicy& pol,
               uint8_t gcs_sysid, uint8_t gcs_compid, std::shared_ptr<ILogger> log);
  ~FenceService();

  /// @brief Upload `poly`. `done` gets kConflict (an upload is running), kNoRoute (needs the IP
  /// link), kTimeout, kDenied (refused by the
  /// autopilot) or success once the autopilot has acknowledged every corner.
  void upload(geo::Polygon poly, Done done);

 private:
  struct Op {
    geo::Polygon poly;
    Done done;
    int silent{0};  // timeouts in a row without a word from the autopilot
    std::optional<uint16_t> last_seq;
    TimerId timer{0};
  };
  Status send_count();
  void send_item(uint16_t seq);
  void arm_timer();
  void on_timeout();
  void on_message(const comms::InboundMessage& in);
  void finish(Status st);

  comms::ICommsPipeline& pipe_;
  IScheduler& sched_;
  const VehicleConfig& vc_;
  const CommandPolicy& pol_;
  uint8_t gcs_sysid_, gcs_compid_;
  std::shared_ptr<ILogger> log_;
  std::optional<Op> op_;
  comms::Subscription sub_;
  std::shared_ptr<bool> alive_ = std::make_shared<bool>(true);
};

}  // namespace rs::vehicle
