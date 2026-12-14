#pragma once
// ParamService: PARAM_REQUEST_READ / PARAM_SET with retries; a set is complete only when the vehicle echoes
// the new value (verified set). Class C8 (config): refused while the IP link is down.
// fetch_all() reads the whole list (PARAM_REQUEST_LIST, then the gaps by index) into table().

#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "rs/common/config.hpp"
#include "rs/common/events.hpp"
#include "rs/common/logger.hpp"
#include "rs/comms/pipeline.hpp"

namespace rs::vehicle {

using ParamCallback = std::function<void(Result<float>)>;

/// Equal as far as a parameter file or a set can tell: a few units in the last decimal digits do not count.
bool param_equal(float a, float b);

/// What the GCS knows of a vehicle's parameters. Values are the last the vehicle reported, whoever changed them.
struct ParamTable {
  enum class State : uint8_t { kNone, kLoading, kReady };
  State state{State::kNone};
  std::map<std::string, float> values;
  size_t expected{0};   // count the vehicle announced, 0 until the first answer
  size_t received{0};   // distinct parameters received by the current or last load
  TimePoint read_at{};  // when the last load finished
  std::string error;    // why the last load failed, "" if it did not
};

class ParamService {
 public:
  ParamService(comms::ICommsPipeline& pipe, IScheduler& sched, const VehicleConfig& vc, const CommandPolicy& pol,
               uint8_t gcs_sysid, uint8_t gcs_compid, std::shared_ptr<ILogger> log, IEventSink& events);
  ~ParamService();

  void get(std::string name, ParamCallback cb);
  void set(std::string name, float value, ParamCallback cb, std::string actor = "system");
  size_t pending() const { return pending_.size(); }

  /// @brief Read every parameter into table(). `cb` gets an error if nothing arrived or a load is already running;
  /// a list that stays incomplete after the retries succeeds with received < expected.
  void fetch_all(std::function<void(Status)> cb);
  const ParamTable& table() const { return table_; }

 private:
  struct Op {
    std::string name;
    std::optional<float> set_value;
    std::vector<ParamCallback> cbs;
    int attempts{0};
    TimerId timer{0};
    std::string actor;
  };
  void send(Op& op);
  void on_timeout(const std::string& name);
  void on_param(const comms::InboundMessage& in);
  void complete(const std::string& name, Result<float> r);
  void on_list_item(const mavlink_param_value_t& pv);
  void arm_list_timer();
  void on_list_idle();
  void finish_list(Status st);

  comms::ICommsPipeline& pipe_;
  IScheduler& sched_;
  const VehicleConfig& vc_;
  const CommandPolicy& pol_;
  uint8_t gcs_sysid_, gcs_compid_;
  std::shared_ptr<ILogger> log_;
  IEventSink& events_;
  std::map<std::string, Op> pending_;
  struct ListOp {
    std::set<uint16_t> seen;  // indices received
    size_t seen_at_idle{0};   // seen.size() at the previous silence, to tell progress from a dead link
    int silent_rounds{0};
    TimerId timer{0};
    std::function<void(Status)> cb;
  };
  std::optional<ListOp> list_;
  ParamTable table_;
  comms::Subscription sub_;
  std::shared_ptr<bool> alive_ = std::make_shared<bool>(true);
};

}  // namespace rs::vehicle
