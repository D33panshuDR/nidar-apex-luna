#include "mavros_source.h"

#include <geometry_msgs/PoseStamped.h>
#include <ros/ros.h>
#include <sensor_msgs/NavSatFix.h>

struct MavrosSource::Impl {
  PoseSources* sink;
  std::unique_ptr<ros::NodeHandle> nh;
  ros::Subscriber local_sub, global_sub;
  std::unique_ptr<ros::AsyncSpinner> spinner;

  void OnLocal(const geometry_msgs::PoseStamped::ConstPtr& m) {
    PoseSample s;
    s.t_ns = int64_t(m->header.stamp.toNSec());
    s.p_enu = {m->pose.position.x, m->pose.position.y, m->pose.position.z};
    s.q_enu_body = {m->pose.orientation.w, m->pose.orientation.x, m->pose.orientation.y,
                    m->pose.orientation.z};
    sink->local.Push(s);
  }

  void OnGlobal(const sensor_msgs::NavSatFix::ConstPtr& m) {
    if (m->status.status < sensor_msgs::NavSatStatus::STATUS_FIX) return;  // no fix
    GeoSample s;
    s.t_ns = int64_t(m->header.stamp.toNSec());
    s.lat_deg = m->latitude;
    s.lon_deg = m->longitude;
    s.alt_m = m->altitude;
    sink->global.Push(s);
  }
};

MavrosSource::MavrosSource(int& argc, char** argv, PoseSources* sink, const MavrosTopics& topics)
    : impl_(new Impl) {
  if (!ros::isInitialized()) {
    ros::init(argc, argv, "nidar_pipeline", ros::init_options::NoSigintHandler);
  }
  impl_->sink = sink;
  impl_->nh.reset(new ros::NodeHandle);
  // tcpNoDelay: no Nagle batching, each pose message is sent as it is published.
  auto hints = ros::TransportHints().tcpNoDelay();
  impl_->local_sub = impl_->nh->subscribe(topics.local_pose, 50, &Impl::OnLocal, impl_.get(), hints);
  impl_->global_sub = impl_->nh->subscribe(topics.global_fix, 20, &Impl::OnGlobal, impl_.get(), hints);
  impl_->spinner.reset(new ros::AsyncSpinner(1));
  impl_->spinner->start();
}

MavrosSource::~MavrosSource() {
  if (impl_->spinner) impl_->spinner->stop();
}

int64_t MavrosSource::RosNowNs() { return int64_t(ros::Time::now().toNSec()); }
