#pragma once
// MissionDesk: the GCS end of the survey -> delivery pipeline. Executor thread only.
//
//  * RS_TARGET_REPORT from scouts  -> TargetReported event + RS_TARGET_ACK back to the scout
//  * targets (fused by rs_mission) -> stored here so every client (UI, rsctl, rs_mission) sees one board
//  * dispatch(vehicle, target)     -> RS_DELIVERY_TASK, re-sent each second until the drone answers
//  * RS_DELIVERY_STATUS            -> task phase + DeliveryPhase event (correlation id "task-<id>")
//  * RS_MODULE_STATUS              -> per-drone rs_air health for the connection-debug panel
//  * set_survey(vehicle, on)       -> RS_MODULE_COMMAND (survey pipeline on/off), re-sent each second with no give-up
//                                     until the drone's status shows the requested state: a network drop or a GCS
//                                     restart never loses a command, and a confirmed state is never re-asserted (a
//                                     rebooted drone stays in its starting state)
//
// Wire values (phases, reasons, health bits) mirror shared/py/rs_common/protocol.py and docs/protocol.md.

#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "rs/common/events.hpp"
#include "rs/common/logger.hpp"
#include "rs/common/scheduler.hpp"
#include "rs/comms/pipeline.hpp"
#include "rs/fleet/fleet.hpp"

namespace rs::app {

/// Delivery phases as sent in RS_DELIVERY_STATUS.phase.
enum class DeliveryPhase : uint8_t {
  kIdle = 0, kAccepted, kTakeoff, kTransit, kDescend, kReleasing, kReleased, kConfirmed, kClimbing, kReturning,
  kDone, kAborted, kRejected,
  kPending = 200,  // GCS-only: sent, no answer yet
  kUnanswered,     // GCS-only: gave up re-sending
};
std::string_view to_string(DeliveryPhase p);
std::string_view delivery_reason_name(uint8_t reason);
bool is_final(DeliveryPhase p);

struct TargetReportRow {
  std::string scout;
  uint8_t sysid{0};
  uint16_t track_id{0};
  uint32_t report_seq{0};
  double lat{0}, lon{0};
  float sigma_m{0};
  float confidence{0};
  uint8_t n_obs{0};
  uint8_t multiplicity{1};
  int64_t observed_unix_ms{0};
  int64_t received_unix_ms{0};
};

/// A fused target as published by rs_mission (UpsertTarget).
struct TargetRow {
  uint32_t id{0};
  double lat{0}, lon{0};
  float sigma_m{0};
  std::string status;  // CANDIDATE, CONFIRMED, TASKED, DELIVERED, FAILED, REJECTED
  uint32_t n_obs{0};
  float confidence{0};
  std::string note;    // why (not) confirmed
  uint32_t task_id{0};
  int64_t updated_unix_ms{0};
};

struct TaskRow {
  uint32_t task_id{0};
  uint32_t target_id{0};
  std::string vehicle;
  uint8_t sysid{0};
  double lat{0}, lon{0};
  float drop_alt_m{0};
  float cruise_alt_m{0};
  uint16_t expiry_s{0};
  DeliveryPhase phase{DeliveryPhase::kPending};
  std::string reason;
  uint8_t kits_mask{0};
  std::string actor;
  int64_t created_unix_ms{0};
  int64_t updated_unix_ms{0};
  int send_attempts{0};
  bool abort_requested{false};
  std::vector<std::pair<std::string, int64_t>> history;  // (phase, unix ms)
};

struct ModuleRow {
  uint8_t sysid{0};
  uint8_t role{0};
  uint8_t health{0};
  uint8_t state{0};
  uint32_t uptime_s{0};
  uint16_t version{0};
  TimePoint last_rx{};
};

/// What the operator last asked of a scout's survey pipeline (RS_MODULE_COMMAND), and whether the drone confirmed it.
struct ModuleWant {
  bool enable{false};
  uint32_t seq{0};
  bool confirmed{false};
  int send_attempts{0};
  std::string actor;
  int64_t since_unix_ms{0};
};

struct DispatchRequest {
  std::string vehicle;     // callsign or sysid of one delivery drone
  uint32_t target_id{0};
  double lat{0}, lon{0};   // drop point
  float drop_alt_m{5};
  uint16_t expiry_s{300};
  std::string actor{"operator"};
};

class MissionDesk {
 public:
  /// @param fleet used to resolve vehicles and check roles; must outlive the desk
  /// @param geofence drop points outside it (with margin) are rejected
  MissionDesk(comms::ICommsPipeline& pipe, IScheduler& sched, const fleet::FleetRegistry& fleet,
              const GeofencePolicy& geofence, double fence_margin_m, uint8_t gcs_sysid, uint8_t gcs_compid,
              std::shared_ptr<ILogger> log, IEventSink& events);

  /// @brief Send a delivery task. Fails if the vehicle is unknown, not a delivery drone, already busy, or the
  /// drop point is outside the geofence. @return the new task id
  [[nodiscard]] Result<uint32_t> dispatch(const DispatchRequest& r);
  /// @brief Ask the drone to abort a task that has not released yet. Re-sent until the drone answers.
  [[nodiscard]] Status abort(uint32_t task_id, const std::string& actor);
  /// @brief Insert or replace a fused target (rs_mission is the author). id must be > 0.
  [[nodiscard]] Status upsert_target(TargetRow t, const std::string& actor);
  void set_auto_dispatch(bool on, const std::string& actor);
  /// @brief Switch a scout's survey pipeline (camera, detector, geotagging, video) on or off. The command is re-sent
  /// every second until the drone's RS_MODULE_STATUS confirms it, however long that takes. Fails for an unknown
  /// vehicle or one that is not a scout. A newer command replaces an unconfirmed older one.
  [[nodiscard]] Status set_survey(const std::string& vehicle, bool on, const std::string& actor);
  std::optional<ModuleWant> module_want(uint8_t sysid) const;
  /// The vehicle's unfinished delivery task, if any (a vehicle with one cannot fly a route).
  std::optional<uint32_t> active_task(uint8_t sysid) const;
  /// Returns the id of the vehicle's running route, if any; dispatch refuses such a vehicle. Set by GcsApp.
  void set_route_check(std::function<std::optional<uint32_t>(uint8_t sysid)> fn) { route_of_ = std::move(fn); }
  bool auto_dispatch() const { return auto_dispatch_; }

  const std::map<uint32_t, TargetRow>& targets() const { return targets_; }
  const std::map<uint32_t, TaskRow>& tasks() const { return tasks_; }
  const std::deque<TargetReportRow>& reports() const { return reports_; }
  std::optional<ModuleRow> module(uint8_t sysid) const;
  /// Forget a removed vehicle's module status (its tasks stay for the record).
  void forget(uint8_t sysid) {
    modules_.erase(sysid);
    module_want_.erase(sysid);
  }

  void tick();  // 1 Hz: re-sends unanswered tasks / aborts. Public for tests.

  static constexpr size_t kMaxReports = 200;
  static constexpr int kMaxSendAttempts = 10;

 private:
  void on_target_report(const comms::InboundMessage& in);
  void on_delivery_status(const comms::InboundMessage& in);
  void on_module_status(const comms::InboundMessage& in);
  void send_task(TaskRow& t, bool abort);
  void send_module_command(uint8_t sysid, ModuleWant& w);
  std::string callsign(uint8_t sysid) const;
  int64_t now_unix_ms() const;

  comms::ICommsPipeline& pipe_;
  IScheduler& sched_;
  const fleet::FleetRegistry& fleet_;
  const GeofencePolicy& fence_;
  double fence_margin_m_;
  uint8_t sysid_, compid_;
  std::shared_ptr<ILogger> log_;
  IEventSink& events_;
  bool auto_dispatch_{false};
  std::function<std::optional<uint32_t>(uint8_t)> route_of_;
  uint32_t next_task_{1};
  std::map<uint32_t, TargetRow> targets_;
  std::map<uint32_t, TaskRow> tasks_;
  std::deque<TargetReportRow> reports_;
  std::map<uint8_t, ModuleRow> modules_;
  std::map<uint8_t, ModuleWant> module_want_;
  uint32_t next_module_seq_{1};
  std::vector<comms::Subscription> subs_;
  std::unique_ptr<PeriodicTimer> timer_;
};

}  // namespace rs::app
