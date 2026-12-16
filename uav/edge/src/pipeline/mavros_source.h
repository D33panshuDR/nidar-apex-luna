// MAVROS -> PoseSources adapter (ROS 1, roscpp). Built only when roscpp is
// found (NIDAR_WITH_ROS). Runs its own spinner thread so pose callbacks are
// never queued behind pipeline work.
#pragma once
#include <memory>
#include <string>

#include "pose_buffer.h"

struct MavrosTopics {
  std::string local_pose = "/mavros/local_position/pose";      // geometry_msgs/PoseStamped
  std::string global_fix = "/mavros/global_position/global";   // sensor_msgs/NavSatFix
};

class MavrosSource {
 public:
  // Calls ros::init if needed; starts subscribing and spinning immediately.
  MavrosSource(int& argc, char** argv, PoseSources* sink, const MavrosTopics& topics = {});
  ~MavrosSource();
  // ROS clock in ns. Equal to CLOCK_REALTIME unless use_sim_time is set.
  static int64_t RosNowNs();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
