// Attaches the vehicle pose at the frame's capture time. Runs right after
// NMS. The pose that brackets the capture time has normally arrived long
// before inference finishes (pose period 20-33 ms vs inference >= 50 ms), so
// the lookup is a binary search under a mutex: microseconds, no waiting.
// `max_wait` only matters when the pose stream stalls.
#pragma once
#include <chrono>

#include "frame.h"

class GeoTagStage : public Stage {
 public:
  GeoTagStage(const PoseSources* poses, std::chrono::milliseconds max_wait)
      : poses_(poses), max_wait_(max_wait) {}
  const char* Name() const override { return "geotag"; }
  void Process(Frame& f) override {
    f.tag.local_status = poses_->local.Lookup(f.t_capture_ns, &f.tag.local, max_wait_);
    f.tag.global_status = poses_->global.Lookup(f.t_capture_ns, &f.tag.global, max_wait_);
  }

 private:
  const PoseSources* poses_;
  std::chrono::milliseconds max_wait_;
};

// Placeholder for GEO-03/GEO-04: pixel -> ground ray (intrinsics, R_body_cam,
// pose) -> lat/lon, then cross-frame clustering. Add it as the next Stage
// after GeoTagStage; it reads f.detections + f.tag and fills f.targets.
