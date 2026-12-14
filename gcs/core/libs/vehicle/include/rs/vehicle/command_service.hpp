#pragma once
// CommandService: reliable COMMAND_LONG / COMMAND_INT delivery to one vehicle (doc 03 M3).
//  * one command in flight per vehicle; a priority queue (SAFETY > MISSION > DEV) behind it
//  * ACK timeout derived from the pipeline's expected RTT; retries with confirmation++
//  * MAV_RESULT_IN_PROGRESS extends the deadline; TEMPORARILY_REJECTED retries after a backoff
//  * a SAFETY command preempts: the in-flight non-safety command and every queued non-safety command are
//    cancelled (a queued takeoff must never run after an RTL)
//  * every outcome is an event (CommandResult) and a log line, with command id, actor and correlation id

#include <array>
#include <deque>
#include <functional>
#include <memory>
#include <optional>

#include "rs/common/config.hpp"
#include "rs/common/events.hpp"
#include "rs/common/logger.hpp"
#include "rs/common/types.hpp"
#include "rs/comms/pipeline.hpp"

namespace rs::vehicle {

enum class Priority : uint8_t { kDev = 0, kMission = 1, kSafety = 2 };
std::string_view to_string(Priority p);

// Who asked and why; travels with every command into logs, events and the audit trail.
struct CommandContext {
  std::string actor{"system"};
  std::string correlation_id;
  Priority priority{Priority::kMission};
};

// A global position (altitude AMSL) for commands that take one.
struct CommandLocation {
  double lat_deg{0};
  double lon_deg{0};
  float alt_amsl_m{0};
};

struct CommandRequest {
  uint16_t command{0};
  std::array<float, 7> params{};
  uint8_t target_compid{1};
  CommandContext ctx;
  // Replaces params 5-7 and sends COMMAND_INT: a float in COMMAND_LONG would be up to a metre off.
  std::optional<CommandLocation> location{};
};

struct CommandOutcome {
  CommandId id;
  uint16_t command{0};
  Status status;                         // ok, or why not
  std::optional<uint8_t> mav_result;     // last COMMAND_ACK result, if any
  int attempts{0};
  Duration elapsed{};
};

using CommandCallback = std::function<void(const CommandOutcome&)>;

class ICommandSender {
 public:
  virtual ~ICommandSender() = default;
  virtual CommandId submit(CommandRequest req, CommandCallback cb) = 0;
};

class CommandService final : public ICommandSender {
 public:
  CommandService(comms::ICommsPipeline& pipe, IScheduler& sched, const VehicleConfig& vc, const CommandPolicy& pol,
                 uint8_t gcs_sysid, uint8_t gcs_compid, std::shared_ptr<ILogger> log, IEventSink& events);
  ~CommandService() override;

  CommandId submit(CommandRequest req, CommandCallback cb) override;
  // Cancels everything (queued and in flight) with kCancelled; e.g. vehicle lost / shutdown.
  void cancel_all(std::string_view reason);

  size_t queued() const { return queue_.size(); }
  bool busy() const { return inflight_.has_value(); }
  nlohmann::json dump() const;

 private:
  struct Pending {
    CommandId id;
    CommandRequest req;
    CommandCallback cb;
    TimePoint submitted{};
    int attempts{0};
    std::optional<uint8_t> last_result;
    TimePoint final_deadline{};  // IN_PROGRESS: overall limit
  };

  void pump();
  void transmit();
  void on_ack(const comms::InboundMessage& in);
  void on_timeout();
  void retry_later(Duration delay);
  void finish(Pending p, Status st);
  Duration ack_timeout() const;
  comms::MessageClass cls_for(Priority p) const;

  comms::ICommsPipeline& pipe_;
  IScheduler& sched_;
  const VehicleConfig& vc_;
  const CommandPolicy& pol_;
  uint8_t gcs_sysid_, gcs_compid_;
  std::shared_ptr<ILogger> log_;
  IEventSink& events_;
  std::deque<Pending> queue_;  // kept sorted by priority (stable within a priority)
  std::optional<Pending> inflight_;
  TimerId timer_{0};
  comms::Subscription ack_sub_;
  std::shared_ptr<bool> alive_ = std::make_shared<bool>(true);
};

}  // namespace rs::vehicle
