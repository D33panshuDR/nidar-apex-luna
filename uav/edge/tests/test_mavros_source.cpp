// Integration test for MavrosSource: needs a running roscore and publishers
// on /mavros/local_position/pose and /mavros/global_position/global (see
// edge/tests/run_ros_test.sh). Checks that samples reach the buffers with
// their header stamps and that a lookup inside the received window works.
#include <chrono>
#include <cstdio>
#include <thread>

#include "../src/pipeline/mavros_source.h"

int main(int argc, char** argv) {
  PoseSources poses;
  MavrosSource src(argc, argv, &poses);
  std::this_thread::sleep_for(std::chrono::seconds(3));
  int64_t t = MavrosSource::RosNowNs() - 100'000'000;  // 100 ms ago: must be bracketed
  PoseSample p;
  GeoSample g;
  LookupStatus ls = poses.local.Lookup(t, &p);
  LookupStatus gs = poses.global.Lookup(t, &g, std::chrono::milliseconds(300));
  std::printf("local=%s p=(%.2f %.2f %.2f)  global=%s lat=%.6f\n", ToString(ls), p.p_enu.x,
              p.p_enu.y, p.p_enu.z, ToString(gs), g.lat_deg);
  bool ok = ls == LookupStatus::kOk && gs == LookupStatus::kOk && p.p_enu.z > 9 && g.lat_deg > 28;
  std::printf(ok ? "mavros source test passed\n" : "mavros source test FAILED\n");
  return ok ? 0 : 1;
}
