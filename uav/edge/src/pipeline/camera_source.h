// Live camera source for the Jetson CSI camera (IMX219 on the Nano dev kit)
// through GStreamer's nvarguscamerasrc. One thread pulls frames; the caller
// gets NV12 in host memory plus the sensor's own capture timestamp, mapped to
// the realtime clock the pose buffers use. Built only when GStreamer's dev
// headers are present (NIDAR_WITH_GST).
#pragma once
#include <memory>
#include <string>

#include "frame.h"

struct CameraOptions {
  // Source: CSI camera (default, nvarguscamerasrc) or a USB/UVC camera when `device` is set.
  std::string device;         // e.g. /dev/video1 -> USB camera through v4l2src (UNTESTED on hardware)
  std::string format = "mjpg";// USB pixel format: "mjpg" (most webcams at 1080p) or "yuyv"
  int sensor_id = 0;
  int width = 1920, height = 1080, fps = 30;  // picks the sensor mode; IMX219: 1920x1080@30, 1280x720@60/120, 3264x1848@28
  int flip_method = 2;        // nvvidconv: 0 none, 2 = 180 deg (camera is mounted upside-down)
  double max_exposure_ms = 0; // >0 caps auto-exposure time (motion blur on a moving UAV); 0 = driver default
  double latency_ms = 0;      // extra constant shift subtracted from every capture stamp (calibrate against a known event)
  // Raw recording: every camera frame (not only the ones the detector keeps) goes to
  // <record_dir>/video.ts (H.264, MPEG-TS so a power cut leaves a playable file) and its
  // capture time to <record_dir>/video_frames.csv (frame_idx,t_capture_ns,pts_ns; row N = video frame N).
  std::string record_dir;
  int record_bitrate = 8000000;
  // Live video to the GCS (the Streams tab): a low-bandwidth H.264 / MPEG-TS stream over UDP, 7 TS packets (1316 B) per
  // datagram, sharing this camera with the detector. Needs a CSI or MJPG camera. Reference-quality defaults: measured on a
  // Jetson Nano, 320x180 @ 5 fps with a 40 kbit/s target = about 71 kbit/s on the wire (640x360 @ 10 fps = 195).
  std::string stream_host;           // empty = off
  int stream_port = 0;               // GCS side: base_port (5600) + the drone's sysid
  int stream_width = 320, stream_height = 180, stream_fps = 5, stream_kbps = 40;
};

struct CameraStats {
  uint64_t frames = 0, gaps = 0;  // gaps: frames the driver/appsink dropped (timestamp jumps)
  double sensor_to_app_ms_mean = 0;  // age of a frame when we receive it
  bool sensor_clock_ok = false;      // false: buffer timestamps were unusable, arrival time is used instead
  uint64_t stream_sent = 0, stream_errors = 0;  // video datagrams sent / failed (a failure never stops the camera)
};

class CameraSource {
 public:
  explicit CameraSource(const CameraOptions& opt);  // throws on pipeline failure
  ~CameraSource();
  // Blocks up to timeout_ms for the next frame. Returns false on timeout / end of stream.
  // Fills f->image (kNv12Host, valid while f->image.owner lives) and f->t_capture_ns.
  bool Pull(Frame* f, int timeout_ms);
  CameraStats Stats() const;
  std::string Description() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
