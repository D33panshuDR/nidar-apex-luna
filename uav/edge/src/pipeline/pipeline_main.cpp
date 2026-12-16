// nidar_pipeline: pipelined LEAF-YOLO detector with per-frame geotagging.
//
// Threads (each stage runs concurrently on a different frame):
//   source  : JPEG decode (offline benchmark, N threads) or the live camera
//   gpu xN  : upload -> letterbox kernel -> model -> candidate kernel. N workers
//             (--workers), each with its own stream + execution context, so one
//             frame's launch/sync gaps are filled by another frame's kernels.
//   post    : NMS -> un-letterbox -> geotag (pose at capture time) -> stages -> sink
//   pose    : direct MAVLink reader (--mavlink) or MAVROS (--ros) filling the pose buffers
//
// Offline mode blocks instead of dropping so every image is scored; live mode
// uses drop-oldest queues so latency never accumulates.
#include <algorithm>
#include <atomic>
#include <netdb.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>

#include <csignal>
#include <cstdio>
#include <iostream>
#include <thread>

#include "../cli_common.h"  // ListImages, StemOf, json, PeakRssKb
#include "backend.h"
#include "bounded_queue.h"
#include "clock_map.h"
#include "frame.h"
#include "geotag_stage.h"
#include "gpu_kernels.h"
#include "mavlink_source.h"
#include "png_write.h"
#ifdef NIDAR_WITH_ROS
#include "mavros_source.h"
#endif
#ifdef NIDAR_WITH_GST
#include "camera_source.h"
#endif

namespace {

#define CK(expr)                                                                       \
  do {                                                                                 \
    cudaError_t e_ = (expr);                                                           \
    if (e_ != cudaSuccess) throw std::runtime_error(std::string(#expr) + ": " + cudaGetErrorString(e_)); \
  } while (0)

std::atomic<bool> g_stop{false};
void OnSignal(int) { g_stop = true; }

struct Options {
  std::string model, images_dir, output;
  float conf = 0.25f, iou = 0.45f;
  int decoders = 2;
  int max_candidates = 16384;
  int fake_pose_hz = 0;  // >0: synthetic pose feed to exercise the geotag path offline
  bool ros = false;
  int pose_wait_ms = 0;
  int repeat = 1;        // passes over the image set (longer steady-state timing)
  int workers = 1;       // parallel GPU workers (own stream + execution context each)
  bool graph = false;    // CUDA-graph the per-frame GPU work (fixed-size input only: live camera)
  // live mode
  bool camera = false;
  int cam_width = 1920, cam_height = 1080, cam_fps = 30, cam_flip = 2;
  double cam_max_exposure_ms = 0, cam_latency_ms = 0;
  bool mavlink = false;
  MavlinkOptions mav;
  double duration_s = 0;  // 0 = until SIGINT (live)
  std::string jsonl;      // one JSON line per frame (live)
  std::string publish_udp;   // HOST:PORT: one JSON datagram per frame for rs_air (docs/reference/protocol.md section 5)
  int publish_max_dets = 200;  // keep a datagram well under 64 KB; detections are sent highest confidence first
  std::string preview_dir;
  int preview_every = 0;
  std::string record_dir;  // raw video + per-frame times + full-rate pose log (live)
  std::string cam_device, cam_format = "mjpg";  // USB camera (v4l2) instead of the CSI camera
  std::string stream_to;                          // HOST:PORT: low-bandwidth H.264/MPEG-TS video for the GCS Streams tab
  int stream_w = 320, stream_h = 180, stream_fps = 5, stream_kbps = 40;
  bool cam_flip_set = false;
};

Options Parse(int argc, char** argv) {
  Options o;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (i + 1 >= argc) throw std::runtime_error("missing value for " + a);
      return argv[++i];
    };
    if (a == "--model") o.model = next();
    else if (a == "--images-dir") o.images_dir = next();
    else if (a == "--output") o.output = next();
    else if (a == "--conf") o.conf = std::stof(next());
    else if (a == "--iou") o.iou = std::stof(next());
    else if (a == "--decoders") o.decoders = std::stoi(next());
    else if (a == "--max-candidates") o.max_candidates = std::stoi(next());
    else if (a == "--fake-pose-hz") o.fake_pose_hz = std::stoi(next());
    else if (a == "--pose-wait-ms") o.pose_wait_ms = std::stoi(next());
    else if (a == "--repeat") o.repeat = std::stoi(next());
    else if (a == "--workers") o.workers = std::stoi(next());
    else if (a == "--graph") o.graph = true;
    else if (a == "--ros") o.ros = true;
    else if (a == "--camera") o.camera = true;
    else if (a == "--cam-width") o.cam_width = std::stoi(next());
    else if (a == "--cam-height") o.cam_height = std::stoi(next());
    else if (a == "--cam-fps") o.cam_fps = std::stoi(next());
    else if (a == "--cam-flip") { o.cam_flip = std::stoi(next()); o.cam_flip_set = true; }
    else if (a == "--cam-device") o.cam_device = next();
    else if (a == "--cam-format") o.cam_format = next();
    else if (a == "--record") o.record_dir = next();
    else if (a == "--stream") o.stream_to = next();
    else if (a == "--stream-size") {
      std::string v = next();
      if (std::sscanf(v.c_str(), "%dx%d", &o.stream_w, &o.stream_h) != 2) throw std::runtime_error("--stream-size wants WxH");
    }
    else if (a == "--stream-fps") o.stream_fps = std::stoi(next());
    else if (a == "--stream-kbps") o.stream_kbps = std::stoi(next());
    else if (a == "--cam-max-exposure-ms") o.cam_max_exposure_ms = std::stod(next());
    else if (a == "--cam-latency-ms") o.cam_latency_ms = std::stod(next());
    else if (a == "--mavlink") o.mavlink = true;
    else if (a == "--mavlink-device") { o.mavlink = true; o.mav.device = next(); }
    else if (a == "--mavlink-baud") o.mav.baud = std::stoi(next());
    else if (a == "--duration") o.duration_s = std::stod(next());
    else if (a == "--jsonl") o.jsonl = next();
    else if (a == "--publish-udp") o.publish_udp = next();
    else if (a == "--publish-max-dets") o.publish_max_dets = std::stoi(next());
    else if (a == "--preview-dir") o.preview_dir = next();
    else if (a == "--preview-every") o.preview_every = std::stoi(next());
    else if (a.rfind("__", 0) == 0 || a.find(":=") != std::string::npos) continue;  // ROS remaps
    else throw std::runtime_error("unknown arg: " + a);
  }
  if (o.model.empty() || o.output.empty() || (!o.camera && o.images_dir.empty()))
    throw std::runtime_error(
        "usage: nidar_pipeline --model M.engine|M.onnx (--images-dir DIR | --camera) --output out.json\n"
        "  [--conf 0.25] [--iou 0.45] [--workers 1] [--graph]\n"
        "  offline: [--decoders 2] [--repeat 1] [--fake-pose-hz 50]\n"
        "  live   : --camera [--cam-width 1920 --cam-height 1080 --cam-fps 30 --cam-flip 2]\n"
        "           [--cam-max-exposure-ms 0] [--cam-latency-ms 0] [--duration S] [--jsonl frames.jsonl]\n"
        "           [--preview-dir D --preview-every N] [--record DIR]  (raw video + pose log)\n"
        "           USB camera: --cam-device /dev/video1 [--cam-format mjpg|yuyv] (flip defaults to 0)\n"
        "           video to the GCS: --stream HOST:PORT [--stream-size 320x180] [--stream-fps 5] [--stream-kbps 40]\n"
        "  pose   : [--mavlink | --mavlink-device /dev/ttyACM0|tcp:HOST:PORT|udpin:HOST:PORT [--mavlink-baud 921600]] | [--ros]\n"
        "  output : [--publish-udp 127.0.0.1:14600 [--publish-max-dets 200]]  (per-frame datagrams for rs_air)");
  if (o.decoders < 1 || o.repeat < 1 || o.max_candidates < 1 || o.workers < 1 || o.publish_max_dets < 0)
    throw std::runtime_error("bad numeric arg");
  if (o.preview_every > 0 && o.preview_dir.empty()) throw std::runtime_error("--preview-every needs --preview-dir");
  if (!o.stream_to.empty() && !o.camera) throw std::runtime_error("--stream needs --camera");
  if (!o.cam_device.empty() && !o.cam_flip_set) o.cam_flip = 0;  // a USB camera is normally mounted upright
  if (!o.record_dir.empty()) {
    if (!o.camera) throw std::runtime_error("--record needs --camera");
    ::mkdir(o.record_dir.c_str(), 0775);
    if (o.mavlink) o.mav.pose_log = o.record_dir + "/pose.csv";
  }
  return o;
}

bool EndsWith(const std::string& s, const char* suf) {
  size_t n = std::strlen(suf);
  return s.size() >= n && s.compare(s.size() - n, n, suf) == 0;
}

// Class-agnostic greedy NMS over candidates sorted by (conf desc, anchor asc),
// matching edge/src/postprocess.h and cv2.dnn.NMSBoxes.
std::vector<Detection> Nms(std::vector<Candidate>& c, float iou_thres) {
  std::sort(c.begin(), c.end(), [](const Candidate& a, const Candidate& b) {
    return a.conf != b.conf ? a.conf > b.conf : a.anchor < b.anchor;
  });
  std::vector<float> area(c.size());
  for (size_t i = 0; i < c.size(); ++i) area[i] = (c[i].x2 - c[i].x1) * (c[i].y2 - c[i].y1);
  std::vector<char> dead(c.size(), 0);
  std::vector<Detection> keep;
  for (size_t i = 0; i < c.size(); ++i) {
    if (dead[i]) continue;
    const Candidate& a = c[i];
    keep.push_back({a.x1, a.y1, a.x2, a.y2, a.conf, a.cls});
    for (size_t j = i + 1; j < c.size(); ++j) {
      if (dead[j]) continue;
      const Candidate& b = c[j];
      float w = std::min(a.x2, b.x2) - std::max(a.x1, b.x1);
      if (w <= 0) continue;
      float h = std::min(a.y2, b.y2) - std::max(a.y1, b.y1);
      if (h <= 0) continue;
      float inter = w * h;
      if (inter / (area[i] + area[j] - inter + 1e-9f) > iou_thres) dead[j] = 1;
    }
  }
  return keep;
}

double Percentile(std::vector<double> v, double p) {
  if (v.empty()) return 0;
  std::sort(v.begin(), v.end());
  return v[std::min(v.size() - 1, size_t(p * (v.size() - 1) + 0.5))];
}

json PoseJson(const Frame& f) {
  json j;
  j["local_status"] = ToString(f.tag.local_status);
  j["global_status"] = ToString(f.tag.global_status);
  if (f.tag.local_status == LookupStatus::kOk) {
    const auto& p = f.tag.local;
    j["p_enu"] = {p.p_enu.x, p.p_enu.y, p.p_enu.z};  // NaN (-> null) when the autopilot has no position yet
    j["q_enu_body_wxyz"] = {p.q_enu_body.w, p.q_enu_body.x, p.q_enu_body.y, p.q_enu_body.z};
  }
  if (f.tag.global_status == LookupStatus::kOk) {
    const auto& g = f.tag.global;
    j["lat_lon_alt"] = {g.lat_deg, g.lon_deg, g.alt_m};
    j["rel_alt_m"] = g.rel_alt_m;
  }
  return j;
}

// Sends one JSON datagram per frame to rs_air (PipelineFrameSource). Contract: docs/reference/protocol.md
// section 5. Fire-and-forget: a missing listener costs nothing and never blocks the post thread.
class UdpPublisher {
 public:
  explicit UdpPublisher(const std::string& hostport) {
    size_t c = hostport.rfind(':');
    if (c == std::string::npos || c == 0) throw std::runtime_error("--publish-udp wants HOST:PORT");
    addrinfo hints{};
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_DGRAM;
    addrinfo* res = nullptr;
    if (getaddrinfo(hostport.substr(0, c).c_str(), hostport.substr(c + 1).c_str(), &hints, &res) != 0 || !res)
      throw std::runtime_error("--publish-udp: cannot resolve " + hostport);
    std::memcpy(&addr_, res->ai_addr, res->ai_addrlen);
    len_ = res->ai_addrlen;
    freeaddrinfo(res);
    fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd_ < 0) throw std::runtime_error("--publish-udp: socket() failed");
  }
  ~UdpPublisher() { ::close(fd_); }
  void Send(const std::string& msg) {
    if (::sendto(fd_, msg.data(), msg.size(), MSG_DONTWAIT, reinterpret_cast<const sockaddr*>(&addr_), len_) < 0)
      ++errors_;
    else
      ++sent_;
  }
  uint64_t Sent() const { return sent_; }
  uint64_t Errors() const { return errors_; }

 private:
  int fd_ = -1;
  sockaddr_storage addr_{};
  socklen_t len_ = 0;
  uint64_t sent_ = 0, errors_ = 0;
};

// The per-frame message: detections in original-image pixels (NMS output is highest confidence first)
// and the vehicle pose interpolated at the frame's capture time.
std::string FrameMessage(const Frame& f, size_t max_dets) {
  json dets = json::array();
  for (size_t i = 0; i < f.detections.size() && i < max_dets; ++i) {
    const auto& d = f.detections[i];
    dets.push_back({d.x1, d.y1, d.x2, d.y2, d.confidence, d.class_id});
  }
  json m = {{"v", 1}, {"frame", f.id}, {"t_capture_ns", f.t_capture_ns},
            {"image_wh", {f.image.width, f.image.height}}, {"dets", dets}, {"pose", PoseJson(f)}};
  return m.dump();
}

// Half-size RGB preview from host NV12 (BT.601 limited range), for eyeballing live frames.
void MakePreview(const ImageBuffer& im, std::vector<uint8_t>* rgb, int* pw, int* ph) {
  int w = im.width / 2, h = im.height / 2;
  rgb->resize(size_t(w) * h * 3);
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x) {
      int sx = 2 * x, sy = 2 * y;
      double Y = (im.y[size_t(sy) * im.y_pitch + sx] - 16) * 1.164;
      const uint8_t* uv = im.uv + size_t(sy / 2) * im.uv_pitch + (sx & ~1);
      double U = uv[0] - 128, V = uv[1] - 128;
      auto c = [](double v) { return uint8_t(std::max(0.0, std::min(255.0, v))); };
      uint8_t* o = &(*rgb)[(size_t(y) * w + x) * 3];
      o[0] = c(Y + 1.596 * V);
      o[1] = c(Y - 0.392 * U - 0.813 * V);
      o[2] = c(Y + 2.017 * U);
    }
  *pw = w;
  *ph = h;
}

void WritePreviewPng(const Frame& f, const std::string& path) {
  std::vector<uint8_t> img = f.preview_rgb;
  const int w = f.preview_w, h = f.preview_h;
  const uint8_t colors[3][3] = {{255, 64, 64}, {64, 255, 64}, {64, 160, 255}};
  for (const auto& d : f.detections) {
    const uint8_t* c = colors[(d.class_id >= 0 ? d.class_id : 0) % 3];
    int x1 = std::max(0, int(d.x1 / 2)), y1 = std::max(0, int(d.y1 / 2));
    int x2 = std::min(w - 1, int(d.x2 / 2)), y2 = std::min(h - 1, int(d.y2 / 2));
    for (int t = 0; t < 2; ++t)
      for (int x = x1; x <= x2; ++x)
        for (int yy : {y1 + t, y2 - t})
          if (yy >= 0 && yy < h) std::memcpy(&img[(size_t(yy) * w + x) * 3], c, 3);
    for (int t = 0; t < 2; ++t)
      for (int y = y1; y <= y2; ++y)
        for (int xx : {x1 + t, x2 - t})
          if (xx >= 0 && xx < w) std::memcpy(&img[(size_t(y) * w + xx) * 3], c, 3);
  }
  WritePng(path, img, w, h);
}

// cudaGraphInstantiate changed signature in CUDA 12 (JetPack 4.6 ships CUDA 10.2).
inline cudaError_t GraphInstantiate(cudaGraphExec_t* exec, cudaGraph_t g) {
#if CUDART_VERSION >= 12000
  return cudaGraphInstantiate(exec, g, 0);
#else
  return cudaGraphInstantiate(exec, g, nullptr, nullptr, 0);
#endif
}

// Per-GPU-worker timing, merged at the end.
struct WorkerStats {
  std::vector<double> enqueue_ms;  // CPU time spent issuing the frame's GPU work (launch-bound indicator)
  std::vector<double> gpu_ms;      // issue -> stream synchronised
  bool graph_active = false;
};

}  // namespace

int main(int argc, char** argv) try {
  Options opt = Parse(argc, argv);
  std::vector<std::string> paths;
  if (!opt.camera) {
    paths = ListImages(opt.images_dir);
    if (paths.empty()) throw std::runtime_error("no .jpg images in " + opt.images_dir);
  }
  if (!opt.record_dir.empty()) {
    json meta = {{"started_realtime_ns", RosNowNs()}, {"model", opt.model}, {"args", json::array()},
                 {"files", {{"video.ts", "H.264 video, every camera frame, in order"},
                            {"video_frames.csv", "row N = video frame N: capture time (realtime ns, same clock as pose.csv) and PTS"},
                            {"pose.csv", "full-rate Pixhawk log; columns documented in mavlink_source.h (att/lpos/gpos/gps)"}}}};
    for (int i = 0; i < argc; ++i) meta["args"].push_back(argv[i]);
    std::ofstream(opt.record_dir + "/meta.json") << meta.dump(1);
  }
  std::signal(SIGINT, OnSignal);
  std::signal(SIGTERM, OnSignal);

  PoseSources poses;
#ifdef NIDAR_WITH_ROS
  std::unique_ptr<MavrosSource> mavros;
  if (opt.ros) mavros.reset(new MavrosSource(argc, argv, &poses));
#else
  if (opt.ros) throw std::runtime_error("built without ROS (NIDAR_WITH_ROS)");
#endif
  std::unique_ptr<MavlinkSource> mavlink;
  if (opt.mavlink) mavlink.reset(new MavlinkSource(opt.mav, &poses));

  // --- GPU workers: each owns a stream, a model/execution context and its buffers ---
  struct Worker {
    cudaStream_t stream = nullptr;
    std::unique_ptr<InferBackend> model;
    Candidate* h_cands = nullptr;
    int* h_count = nullptr;
    Candidate* d_cands = nullptr;
    int* d_count = nullptr;
    uint8_t* d_src = nullptr;
    size_t d_src_cap = 0;
    cudaGraph_t graph = nullptr;
    cudaGraphExec_t graph_exec = nullptr;
    LetterboxGeom graph_geom{};
  };
  std::vector<Worker> workers(opt.workers);
  for (auto& w : workers) {
    CK(cudaStreamCreateWithFlags(&w.stream, cudaStreamNonBlocking));
    if (EndsWith(opt.model, ".engine")) {
#ifdef NIDAR_WITH_TRT
      w.model = MakeTrtBackend(opt.model, w.stream);
#else
      throw std::runtime_error("built without TensorRT");
#endif
    } else {
#ifdef NIDAR_WITH_ORT
      w.model = MakeOrtBackend(opt.model, w.stream);
#else
      throw std::runtime_error("built without ONNX Runtime");
#endif
    }
    // Candidate buffer in mapped pinned host memory: the decode kernel writes it
    // directly (zero-copy on Jetson's shared memory), so there is no D2H copy.
    CK(cudaHostAlloc(reinterpret_cast<void**>(&w.h_cands), sizeof(Candidate) * opt.max_candidates, cudaHostAllocMapped));
    CK(cudaHostAlloc(reinterpret_cast<void**>(&w.h_count), sizeof(int), cudaHostAllocMapped));
    CK(cudaHostGetDevicePointer(reinterpret_cast<void**>(&w.d_cands), w.h_cands, 0));
    CK(cudaHostGetDevicePointer(reinterpret_cast<void**>(&w.d_count), w.h_count, 0));
  }
  InferBackend& m0 = *workers[0].model;
  std::cerr << "backend=" << m0.Name() << " input=" << m0.InputW() << "x" << m0.InputH() << " anchors="
            << m0.NumAnchors() << " stride=" << m0.Stride() << " workers=" << opt.workers
            << (opt.graph ? " cuda-graph" : "") << "\n";
  if (m0.Stride() < 6) throw std::runtime_error("output is not YOLOv7 raw (5+classes)");

  // Warm-up (cuDNN/TensorRT tactic selection, lazy allocations) before timing.
  for (auto& w : workers)
    for (int i = 0; i < 3; ++i) {
      CK(cudaMemsetAsync(w.model->InputDevice(), 0, sizeof(float) * 3 * w.model->InputW() * w.model->InputH(), w.stream));
      w.model->Enqueue();
      CK(cudaStreamSynchronize(w.stream));
    }

  std::atomic<bool> stop{false};
  std::thread fake_pose;
  if (opt.fake_pose_hz > 0) {
    fake_pose = std::thread([&] {
      auto period = std::chrono::nanoseconds(1'000'000'000 / opt.fake_pose_hz);
      double k = 0;
      while (!stop) {
        int64_t t = RosNowNs();
        poses.local.Push({t, {k, 0.5 * k, 30.0}, {1, 0, 0, 0}});
        poses.global.Push({t, 28.6 + 1e-6 * k, 77.2, 250.0});
        k += 1;
        std::this_thread::sleep_for(period);
      }
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(200));  // let history fill
  }

  const bool live = opt.camera;
  const size_t total = live ? 0 : paths.size() * size_t(opt.repeat);
  BoundedQueue<Frame> to_gpu(live ? 2 : 4, /*drop_oldest=*/live);
  BoundedQueue<Frame> to_post(live ? 4 : 4, /*drop_oldest=*/false);

  // --- source ---
  std::atomic<size_t> next{0};
  std::atomic<int> decoders_left{opt.decoders};
  std::vector<std::thread> decoders;
  std::thread camera_thread;
  std::atomic<uint64_t> cam_frames{0};
#ifdef NIDAR_WITH_GST
  std::unique_ptr<CameraSource> camera;
#endif
  if (live) {
#ifdef NIDAR_WITH_GST
    CameraOptions co;
    co.width = opt.cam_width;
    co.height = opt.cam_height;
    co.fps = opt.cam_fps;
    co.flip_method = opt.cam_flip;
    co.max_exposure_ms = opt.cam_max_exposure_ms;
    co.latency_ms = opt.cam_latency_ms;
    co.device = opt.cam_device;
    co.format = opt.cam_format;
    co.record_dir = opt.record_dir;
    if (!opt.stream_to.empty()) {
      size_t c = opt.stream_to.rfind(':');
      if (c == std::string::npos || c == 0) throw std::runtime_error("--stream wants HOST:PORT");
      co.stream_host = opt.stream_to.substr(0, c);
      co.stream_port = std::stoi(opt.stream_to.substr(c + 1));
      co.stream_width = opt.stream_w;
      co.stream_height = opt.stream_h;
      co.stream_fps = opt.stream_fps;
      co.stream_kbps = opt.stream_kbps;
    }
    camera.reset(new CameraSource(co));
    std::cerr << "camera: " << camera->Description() << "\n";
    camera_thread = std::thread([&] {
      uint64_t id = 0;
      while (!g_stop) {
        Frame f;
        if (!camera->Pull(&f, 500)) continue;
        f.id = id++;
        ++cam_frames;
        if (opt.preview_every > 0 && f.id % opt.preview_every == 0)
          MakePreview(f.image, &f.preview_rgb, &f.preview_w, &f.preview_h);
        to_gpu.Push(std::move(f));
      }
      to_gpu.Close();
    });
#else
    throw std::runtime_error("built without GStreamer (NIDAR_WITH_GST): no camera support");
#endif
  } else {
    for (int d = 0; d < opt.decoders; ++d) {
      decoders.emplace_back([&] {
        for (size_t i; !g_stop && (i = next++) < total;) {  // Ctrl-C / SIGTERM stops offline runs cleanly too
          const std::string& p = paths[i % paths.size()];
          Frame f;
          f.id = i;
          f.name = StemOf(p);
          int w, h, ch;
          unsigned char* px = stbi_load(p.c_str(), &w, &h, &ch, 3);
          if (!px) {  // skip unreadable images instead of killing the process from a worker thread
            std::cerr << "warning: cannot decode " << p << "\n";
            continue;
          }
          f.image.format = PixelFormat::kRgb8;
          f.image.width = w;
          f.image.height = h;
          f.image.host_rgb.assign(px, px + size_t(w) * h * 3);
          stbi_image_free(px);
          f.t_capture_ns = RosNowNs();  // offline: "captured" when decoded
          if (!to_gpu.Push(std::move(f))) return;
        }
        if (--decoders_left == 0) to_gpu.Close();
      });
    }
  }

  // --- gpu workers ---
  std::vector<WorkerStats> wstats(opt.workers);
  std::atomic<int> workers_left{opt.workers};
  std::vector<std::thread> gpu;
  for (int wi = 0; wi < opt.workers; ++wi) {
    gpu.emplace_back([&, wi] {
      Worker& w = workers[wi];
      WorkerStats& ws = wstats[wi];
      InferBackend& model = *w.model;
      Frame f;
      try {
        while (to_gpu.Pop(&f)) {
          f.t_gpu_start_ns = RosNowNs();
          const int64_t c0 = MonoNowNs();
          LetterboxGeom g = MakeLetterbox(f.image.width, f.image.height, model.InputW(), model.InputH(), true);
          const uint8_t *y = nullptr, *uv = nullptr;
          int y_pitch = 0, uv_pitch = 0;
          const bool rgb = f.image.format == PixelFormat::kRgb8;
          const bool host_nv12 = f.image.format == PixelFormat::kNv12Host;
          if (rgb || host_nv12) {
            size_t n = rgb ? f.image.host_rgb.size()
                           : size_t(f.image.uv - f.image.y) + size_t(f.image.uv_pitch) * (f.image.height / 2);
            if (n > w.d_src_cap) {
              cudaFree(w.d_src);
              CK(cudaMalloc(reinterpret_cast<void**>(&w.d_src), n));
              w.d_src_cap = n;
              if (w.graph_exec) {  // buffer moved: the captured graph points at the old one
                cudaGraphExecDestroy(w.graph_exec);
                cudaGraphDestroy(w.graph);
                w.graph_exec = nullptr;
                w.graph = nullptr;
              }
            }
            CK(cudaMemcpyAsync(w.d_src, rgb ? static_cast<const void*>(f.image.host_rgb.data())
                                            : static_cast<const void*>(f.image.y),
                               n, cudaMemcpyHostToDevice, w.stream));
            if (host_nv12) {
              y = w.d_src;
              uv = w.d_src + (f.image.uv - f.image.y);
              y_pitch = f.image.y_pitch;
              uv_pitch = f.image.uv_pitch;
            }
          } else {
            y = f.image.y;
            uv = f.image.uv;
            y_pitch = f.image.y_pitch;
            uv_pitch = f.image.uv_pitch;
          }
          auto issue = [&] {
            if (rgb) LetterboxRgb8ToChw(w.d_src, f.image.width * 3, g, model.InputDevice(), w.stream);
            else LetterboxNv12ToChw(y, y_pitch, uv, uv_pitch, g, false, model.InputDevice(), w.stream);
            model.Enqueue();
            DecodeYoloV7Candidates(model.OutputDevice(), model.NumAnchors(), model.Stride(), opt.conf, w.d_cands,
                                   w.d_count, opt.max_candidates, w.stream);
          };
          // CUDA graph: capture the letterbox -> model -> decode sequence once (fixed-size
          // NV12 camera input), then replay it with one launch per frame instead of
          // hundreds of individual kernel launches.
          if (opt.graph && host_nv12) {
            if (!w.graph_exec) {
              CK(cudaStreamSynchronize(w.stream));  // the upload above must not be inside the capture
              if (cudaStreamBeginCapture(w.stream, cudaStreamCaptureModeThreadLocal) == cudaSuccess) {
                issue();
                cudaError_t e1 = cudaStreamEndCapture(w.stream, &w.graph);
                if (e1 == cudaSuccess && w.graph && GraphInstantiate(&w.graph_exec, w.graph) == cudaSuccess) {
                  ws.graph_active = true;
                } else {
                  std::cerr << "warning: CUDA graph capture failed (" << cudaGetErrorString(e1) << "); running without\n";
                  cudaGetLastError();
                  w.graph_exec = nullptr;
                  opt.graph = false;
                }
              } else {
                cudaGetLastError();
                opt.graph = false;
              }
            }
          }
          if (opt.graph && w.graph_exec) CK(cudaGraphLaunch(w.graph_exec, w.stream));
          else issue();
          const int64_t c1 = MonoNowNs();
          CK(cudaStreamSynchronize(w.stream));
          int n = std::min(*w.h_count, opt.max_candidates);
          if (*w.h_count > opt.max_candidates)
            std::cerr << "warning: " << *w.h_count << " candidates > --max-candidates, truncated\n";
          // Copy out of the shared buffer before the next frame overwrites it.
          f.candidates.assign(w.h_cands, w.h_cands + n);
          f.scale = g.scale;
          f.pad_x = g.pad_x;
          f.pad_y = g.pad_y;
          f.image.host_rgb.clear();
          f.image.host_rgb.shrink_to_fit();
          f.image.owner.reset();  // release the camera buffer as soon as possible
          f.t_gpu_done_ns = RosNowNs();
          ws.enqueue_ms.push_back((c1 - c0) / 1e6);
          ws.gpu_ms.push_back((MonoNowNs() - c0) / 1e6);
          if (!to_post.Push(std::move(f))) break;
        }
      } catch (const std::exception& e) {
        std::cerr << "gpu worker error: " << e.what() << "\n";
        g_stop = true;
        to_gpu.Close();
      }
      if (--workers_left == 0) to_post.Close();
    });
  }

  // --- post thread ---
  std::vector<std::unique_ptr<Stage>> stages;
  stages.emplace_back(new GeoTagStage(&poses, std::chrono::milliseconds(opt.pose_wait_ms)));
  json predictions = json::array();
  std::vector<double> lat_total, lat_gpu, lat_queue, lat_post;
  std::vector<int64_t> done_ns;
  std::vector<double> stage_us(stages.size(), 0);
  std::ofstream jsonl;
  if (!opt.jsonl.empty()) jsonl.open(opt.jsonl);
  std::unique_ptr<UdpPublisher> publisher;
  if (!opt.publish_udp.empty()) publisher.reset(new UdpPublisher(opt.publish_udp));
  std::atomic<uint64_t> done_count{0}, geotag_ok{0}, dets_total{0};
  std::atomic<double> last_lat_ms{0};
  const bool want_geotag = opt.fake_pose_hz > 0 || opt.ros || opt.mavlink;
  std::thread post([&] {
    Frame f;
    while (to_post.Pop(&f)) {
      f.detections = Nms(f.candidates, opt.iou);
      for (auto& d : f.detections) Unletterbox(d, f.scale, f.pad_x, f.pad_y);
      for (size_t s = 0; s < stages.size(); ++s) {
        int64_t t0 = MonoNowNs();
        stages[s]->Process(f);
        stage_us[s] += (MonoNowNs() - t0) / 1e3;
      }
      f.t_post_done_ns = RosNowNs();

      lat_total.push_back((f.t_post_done_ns - f.t_capture_ns) / 1e6);
      lat_queue.push_back((f.t_gpu_start_ns - f.t_capture_ns) / 1e6);
      lat_gpu.push_back((f.t_gpu_done_ns - f.t_gpu_start_ns) / 1e6);
      lat_post.push_back((f.t_post_done_ns - f.t_gpu_done_ns) / 1e6);
      done_ns.push_back(f.t_post_done_ns);
      last_lat_ms = lat_total.back();
      ++done_count;
      dets_total += f.detections.size();
      if (f.tag.local_status == LookupStatus::kOk) ++geotag_ok;

      if (publisher) publisher->Send(FrameMessage(f, size_t(opt.publish_max_dets)));
      if (!live && f.id < paths.size()) {  // offline: record each image once (first pass)
        json dets = json::array();
        for (const auto& d : f.detections)
          dets.push_back({{"class_id", d.class_id}, {"confidence", d.confidence},
                          {"bbox_xyxy", {d.x1, d.y1, d.x2, d.y2}}});
        json item = {{"image_id", f.name}, {"image_h", f.image.height}, {"image_w", f.image.width},
                     {"t_capture_ns", f.t_capture_ns}, {"detections", dets}};
        if (want_geotag) item["geotag"] = PoseJson(f);
        predictions.push_back(item);
      }
      if (live && jsonl.is_open()) {
        json dets = json::array();
        for (const auto& d : f.detections) dets.push_back({d.x1, d.y1, d.x2, d.y2, d.confidence, d.class_id});
        json item = {{"frame", f.id}, {"t_capture_ns", f.t_capture_ns}, {"image_wh", {f.image.width, f.image.height}},
                     {"dets_xyxy_conf_cls", dets}, {"latency_ms", lat_total.back()}};
        if (want_geotag) item["geotag"] = PoseJson(f);
        jsonl << item.dump() << "\n";
      }
      if (!f.preview_rgb.empty()) {
        char name[64];
        std::snprintf(name, sizeof(name), "/frame_%06llu.png", (unsigned long long)f.id);
        WritePreviewPng(f, opt.preview_dir + name);
      }
    }
  });

  // --- main thread: wait for the end, print live stats ---
  const int64_t t_start = MonoNowNs();
  uint64_t prev_done = 0, prev_cam = 0;
  int64_t prev_t = t_start;
  auto report = [&](bool final_line) {
    int64_t now = MonoNowNs();
    double dt = (now - prev_t) / 1e9;
    if (dt <= 0) return;
    uint64_t d = done_count, c = cam_frames;
    std::fprintf(stderr, "[%5.1fs] out %5.1f fps", (now - t_start) / 1e9, (d - prev_done) / dt);
    if (live) std::fprintf(stderr, "  cam %5.1f fps  dropped %zu", (c - prev_cam) / dt, to_gpu.Dropped());
    std::fprintf(stderr, "  latency %.0f ms  dets %llu  geotag_ok %llu/%llu", last_lat_ms.load(),
                 (unsigned long long)dets_total.load(), (unsigned long long)geotag_ok.load(), (unsigned long long)d);
    if (mavlink) {
      MavlinkStats ms = mavlink->Stats();
      std::fprintf(stderr, "  mav[conn=%d att=%llu gps_fix=%d]", ms.connected, (unsigned long long)ms.attitude, ms.gps_fix_type);
    }
    std::fprintf(stderr, final_line ? "\n" : "\n");
    prev_done = d;
    prev_cam = c;
    prev_t = now;
  };
  if (live) {
    while (!g_stop && (opt.duration_s <= 0 || (MonoNowNs() - t_start) / 1e9 < opt.duration_s)) {
      std::this_thread::sleep_for(std::chrono::milliseconds(2000));
      report(false);
    }
    g_stop = true;
    camera_thread.join();
  } else {
    for (auto& t : decoders) t.join();
  }
  for (auto& t : gpu) t.join();
  post.join();
  stop = true;
  if (fake_pose.joinable()) fake_pose.join();

  // Throughput over the steady part (skip the first 10% of frames).
  size_t skip = done_ns.size() / 10;
  double fps = 0;
  if (done_ns.size() > skip + 1) {
    std::vector<int64_t> s(done_ns);
    std::sort(s.begin(), s.end());
    fps = double(s.size() - 1 - skip) / ((s.back() - s[skip]) / 1e9);
  }
  auto lat = [](const std::vector<double>& v) {
    return json{{"p50", Percentile(v, 0.5)}, {"p95", Percentile(v, 0.95)}, {"max", Percentile(v, 1.0)}};
  };
  std::vector<double> enq, gpums;
  bool graph_active = false;
  for (auto& ws : wstats) {
    enq.insert(enq.end(), ws.enqueue_ms.begin(), ws.enqueue_ms.end());
    gpums.insert(gpums.end(), ws.gpu_ms.begin(), ws.gpu_ms.end());
    graph_active |= ws.graph_active;
  }
  json out;
  out["mode"] = live ? "live" : "offline";
  out["predictions"] = predictions;
  out["num_images"] = paths.size();
  out["frames_processed"] = done_ns.size();
  out["fps_steady"] = fps;
  out["latency_ms"] = {{"capture_to_result", lat(lat_total)}, {"queue_wait", lat(lat_queue)},
                       {"gpu", lat(lat_gpu)}, {"post", lat(lat_post)},
                       {"gpu_issue_cpu", lat(enq)}, {"gpu_stage_total", lat(gpums)}};
  json st;
  for (size_t s = 0; s < stages.size(); ++s) st[stages[s]->Name()] = stage_us[s] / std::max<size_t>(1, done_ns.size());
  out["stage_mean_us"] = st;
  out["peak_rss_mb"] = PeakRssKb() / 1024.0;
  out["backend"] = m0.Name();
  out["workers"] = opt.workers;
  out["cuda_graph"] = graph_active;
  out["input_wh"] = {m0.InputW(), m0.InputH()};
  out["model_path"] = opt.model;
  out["format"] = "yolov7_raw";
  out["pose_dropped_out_of_order"] = poses.local.DroppedOutOfOrder();
  out["geotag_local_ok_frames"] = geotag_ok.load();
  if (live) {
    out["dropped_by_queue"] = to_gpu.Dropped();
    out["camera_frames"] = cam_frames.load();
#ifdef NIDAR_WITH_GST
    CameraStats cs = camera->Stats();
    out["camera"] = {{"gaps", cs.gaps}, {"sensor_clock_ok", cs.sensor_clock_ok}, {"sensor_to_app_ms_mean", cs.sensor_to_app_ms_mean},
                     {"stream_sent", cs.stream_sent}, {"stream_errors", cs.stream_errors}};
#endif
  }
  if (mavlink) {
    MavlinkStats ms = mavlink->Stats();
    out["mavlink"] = {{"attitude_msgs", ms.attitude}, {"local_pos_msgs", ms.local_pos}, {"global_pos_msgs", ms.global_pos},
                      {"bad_crc", ms.bad_crc}, {"reconnects", ms.reconnects}, {"gps_fix_type", ms.gps_fix_type}};
  }
  if (publisher) out["published"] = {{"to", opt.publish_udp}, {"sent", publisher->Sent()}, {"errors", publisher->Errors()}};
  std::ofstream(opt.output) << out.dump(1);
  std::cerr << "wrote " << opt.output << ": " << done_ns.size() << " frames, " << fps
            << " FPS, latency p50 " << Percentile(lat_total, 0.5) << " ms (gpu p50 "
            << Percentile(lat_gpu, 0.5) << " ms, issue-cpu p50 " << Percentile(enq, 0.5) << " ms)\n";

  mavlink.reset();
  for (auto& w : workers) {
    if (w.graph_exec) cudaGraphExecDestroy(w.graph_exec);
    if (w.graph) cudaGraphDestroy(w.graph);
    cudaFree(w.d_src);
    cudaFreeHost(w.h_cands);
    cudaFreeHost(w.h_count);
    w.model.reset();
    cudaStreamDestroy(w.stream);
  }
  return 0;
} catch (const std::exception& e) {
  std::cerr << "error: " << e.what() << "\n";
  return 1;
}
