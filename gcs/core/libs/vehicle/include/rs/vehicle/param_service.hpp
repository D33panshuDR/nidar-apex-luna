#pragma once
// ParamService: PARAM_REQUEST_READ / PARAM_SET with retries; a set is complete only when the vehicle echoes
// the new value (verified set). Class C8 (config): refused while the IP link is down.

#include <functional>
#include <map>
#include <memory>

#include "rs/common/config.hpp"
#include "rs/common/events.hpp"
#include "rs/common/logger.hpp"
#include "rs/comms/pipeline.hpp"

namespace rs::vehicle {

using ParamCallback = std::function<void(Result<float>)>;

class ParamService {
 public:
  ParamService(comms::ICommsPipeline& pipe, IScheduler& sched, const VehicleConfig& vc, const CommandPolicy& pol,
               uint8_t gcs_sysid, uint8_t gcs_compid, std::shared_ptr<ILogger> log, IEventSink& events);
  ~ParamService();

  void get(std::string name, ParamCallback cb);
  void set(std::string name, float value, ParamCallback cb, std::string actor = "system");
  size_t pending() const { return pending_.size(); }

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

  comms::ICommsPipeline& pipe_;
  IScheduler& sched_;
  const VehicleConfig& vc_;
  const CommandPolicy& pol_;
  uint8_t gcs_sysid_, gcs_compid_;
  std::shared_ptr<ILogger> log_;
  IEventSink& events_;
  std::map<std::string, Op> pending_;
  comms::Subscription sub_;
  std::shared_ptr<bool> alive_ = std::make_shared<bool>(true);
};

}  // namespace rs::vehicle
