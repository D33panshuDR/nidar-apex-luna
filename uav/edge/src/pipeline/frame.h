// The record that flows through the pipeline, and the hook later stages
// (geolocation, tracking, publishing) attach to.
//
//   source -> [GPU: preprocess + infer + candidate decode] -> [post: NMS,
//   geotag, stages...] -> sink
//
// Everything a later stage needs about a frame lives here, so adding the
// geolocation stage (pixel -> ground ray -> lat/lon -> clustering) is a new
// Stage subclass plus fields in GeoTarget, not a change to the threads.
#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "../postprocess.h"  // Detection
#include "candidate.h"
#include "pose_buffer.h"

// Pixel layout of the frame as it arrives from the source.
enum class PixelFormat {
  kRgb8,  // packed RGB, host memory (JPEG-directory source)
  kNv12,  // Y plane + interleaved UV, device-accessible
  kNv12Host,  // Y plane + interleaved UV in host memory (GStreamer camera source); the GPU stage uploads it
};

struct ImageBuffer {
  PixelFormat format = PixelFormat::kRgb8;
  int width = 0, height = 0;
  // kRgb8: host bytes, width*height*3 (pitch = width*3).
  std::vector<uint8_t> host_rgb;
  // kNv12: device-accessible pointers + pitches, owned by the source.
  const uint8_t* y = nullptr;
  const uint8_t* uv = nullptr;
  int y_pitch = 0, uv_pitch = 0;
  std::shared_ptr<void> owner;  // keeps a camera buffer alive until the GPU stage is done
};

// Where the camera was and how it was pointing at the frame's capture time.
struct GeoTag {
  LookupStatus local_status = LookupStatus::kEmpty;
  LookupStatus global_status = LookupStatus::kEmpty;
  PoseSample local;   // valid when local_status == kOk
  GeoSample global;   // valid when global_status == kOk
};

// One geolocated detection. Filled by the (future) geolocation stage.
struct GeoTarget {
  int detection_index = -1;
  double lat_deg = 0, lon_deg = 0, alt_m = 0;
  bool valid = false;
};

struct Frame {
  uint64_t id = 0;
  std::string name;          // image stem (offline) or empty (camera)
  int64_t t_capture_ns = 0;  // sensor capture time, ROS clock (see clock_map.h)

  ImageBuffer image;

  // Letterbox mapping model input -> original image (filled by the GPU stage).
  float scale = 1, pad_x = 0, pad_y = 0;

  std::vector<Candidate> candidates;  // above conf threshold, before NMS (model pixels)
  std::vector<Detection> detections;  // final, in original-image pixels

  GeoTag tag;
  std::vector<GeoTarget> targets;

  // Optional preview (live mode, every Nth frame): small RGB copy for drawing boxes on.
  std::vector<uint8_t> preview_rgb;
  int preview_w = 0, preview_h = 0;

  // Stage timestamps (ROS clock, ns) for latency accounting.
  int64_t t_gpu_start_ns = 0, t_gpu_done_ns = 0, t_post_done_ns = 0;
};

// A post-inference step. Runs on the post thread, in order, once per frame.
class Stage {
 public:
  virtual ~Stage() = default;
  virtual const char* Name() const = 0;
  virtual void Process(Frame& f) = 0;
};
