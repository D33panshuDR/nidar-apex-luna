#!/usr/bin/env bash
# Builds and runs test_mavros_source inside a ROS 1 image (the dev PC has no
# host ROS). Default image is Melodic = what JetPack 4.6 runs (Ubuntu 18.04,
# GCC 7.5). Fakes MAVROS with `rostopic pub -s` (-s: fresh stamp per message).
# Usage: edge/tests/run_ros_test.sh            (ROS_IMAGE=... to override)
set -euo pipefail
edge="$(cd "$(dirname "$0")/.." && pwd)"
image="${ROS_IMAGE:-ros:melodic-ros-base}"
docker run --rm -v "$edge":/edge:ro "$image" bash -c '
set -e
R=$(ls -d /opt/ros/*)
source $R/setup.bash
mkdir -p /tmp/b && cd /tmp/b
g++ -std=c++14 -O2 -Wall -I$R/include \
  /edge/tests/test_mavros_source.cpp /edge/src/pipeline/mavros_source.cpp \
  -L$R/lib -Wl,-rpath,$R/lib \
  -lroscpp -lrosconsole -lroscpp_serialization -lrostime -lpthread -o test_mavros_source
roscore >/dev/null 2>&1 &
sleep 3
rostopic pub -s -r 50 /mavros/local_position/pose geometry_msgs/PoseStamped \
  "{header: {stamp: now, frame_id: map}, pose: {position: {x: 1, y: 2, z: 10}, orientation: {w: 1}}}" >/dev/null 2>&1 &
rostopic pub -s -r 5 /mavros/global_position/global sensor_msgs/NavSatFix \
  "{header: {stamp: now}, status: {status: 0}, latitude: 28.6, longitude: 77.2, altitude: 250}" >/dev/null 2>&1 &
sleep 3
./test_mavros_source
'
