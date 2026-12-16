#include "camera_source.h"

#include <gst/app/gstappsink.h>
#include <gst/gst.h>
#include <gst/video/video.h>

#include <netdb.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <thread>

#include "clock_map.h"

struct CameraSource::Impl {
  CameraOptions opt;
  GstElement* pipeline = nullptr;
  GstElement* sink = nullptr;
  std::string desc;
  std::atomic<int64_t> mono_to_real_ns{0};
  std::atomic<int64_t> last_offset_refresh{0};
  std::ofstream rec_csv;
  uint64_t rec_frames = 0;
  int64_t base_time_ns = 0;
  int64_t last_pts_ns = -1;
  CameraStats stats;
  double age_sum_ms = 0;
  // Video stream sender: MPEG-TS datagrams pulled from an appsink and sent with our own socket, so that no network
  // error (no route, interface down, receiver gone) can ever reach the camera pipeline. Send errors are only counted.
  GstElement* stream_sink = nullptr;
  std::thread stream_thread;
  std::atomic<bool> stream_stop{false};
  std::atomic<uint64_t> stream_sent{0}, stream_errors{0};
};

namespace {
struct Mapped {
  GstSample* sample;
  GstBuffer* buffer;
  GstMapInfo info;
  ~Mapped() {
    gst_buffer_unmap(buffer, &info);
    gst_sample_unref(sample);
  }
};
}  // namespace

CameraSource::CameraSource(const CameraOptions& opt) : impl_(new Impl) {
  impl_->opt = opt;
  gst_init(nullptr, nullptr);
  std::string exposure;
  if (opt.max_exposure_ms > 0) {
    char e[96];
    std::snprintf(e, sizeof(e), " exposuretimerange=\"%d %d\"", 34000, int(opt.max_exposure_ms * 1e6));
    exposure = e;
  }
  char buf[1024];
  // Source up to the point where frames are still in GPU memory (CSI, or the MJPG decoder's output). The stream
  // branch splits off here: GStreamer 1.14's videorate only negotiates on GPU-memory frames straight from the source.
  std::string src;
  const bool use_yuyv = !opt.device.empty() && opt.format == "yuyv";
  if (opt.device.empty()) {
    std::snprintf(buf, sizeof(buf),
                  "nvarguscamerasrc sensor-id=%d%s ! video/x-raw(memory:NVMM),width=%d,height=%d,framerate=%d/1,format=NV12",
                  opt.sensor_id, exposure.c_str(), opt.width, opt.height, opt.fps);
  } else if (use_yuyv) {
    std::snprintf(buf, sizeof(buf), "v4l2src device=%s ! video/x-raw,format=YUY2,width=%d,height=%d,framerate=%d/1",
                  opt.device.c_str(), opt.width, opt.height, opt.fps);
  } else {
    std::snprintf(buf, sizeof(buf),
                  "v4l2src device=%s ! image/jpeg,width=%d,height=%d,framerate=%d/1 ! nvv4l2decoder mjpeg=1",
                  opt.device.c_str(), opt.width, opt.height, opt.fps);
  }
  src = buf;
  std::string desc = src;
  if (!opt.stream_host.empty()) {
    if (use_yuyv) throw std::runtime_error("the video stream needs a CSI or MJPG camera (not --cam-format yuyv)");
    if (opt.stream_port <= 0 || opt.stream_fps < 1 || opt.stream_fps > opt.fps || opt.stream_kbps < 20)
      throw std::runtime_error("bad stream options (port, fps 1..camera fps, kbps >= 20)");
    // A receiver can join at any time (UDP, no handshake), so every 2 s the encoder must emit a real IDR frame
    // (idrinterval) and h264parse must put the SPS/PPS parameter sets in front of it (config-interval=-1);
    // without both, the stream carries one IDR and one SPS/PPS at the very start and a late receiver never decodes it.
    // Branch 1 (this one): drop frames to stream_fps, scale, H.264, MPEG-TS, UDP. Leaky 2-buffer queue: a slow
    // encoder or network can never stall the detector (it only holds two camera buffers).
    std::snprintf(buf, sizeof(buf),
                  " ! tee name=ts "
                  "ts. ! queue max-size-buffers=2 leaky=downstream ! videorate drop-only=true ! "
                  "video/x-raw(memory:NVMM),framerate=%d/1 ! nvvidconv flip-method=%d ! "
                  "video/x-raw(memory:NVMM),width=%d,height=%d,format=NV12 ! "
                  "nvv4l2h264enc bitrate=%d insert-sps-pps=true iframeinterval=%d idrinterval=%d ! "
                  "h264parse config-interval=-1 ! mpegtsmux alignment=7 ! "
                  "appsink name=stream_sink max-buffers=200 drop=true sync=false emit-signals=false "
                  "ts. ! queue max-size-buffers=2 leaky=downstream",
                  opt.stream_fps, opt.flip_method, opt.stream_width, opt.stream_height, opt.stream_kbps * 1000,
                  2 * opt.stream_fps, 2 * opt.stream_fps);
    desc += buf;
  }
  // Detector branch: convert (and flip) to system-memory NV12.
  std::snprintf(buf, sizeof(buf), " ! nvvidconv flip-method=%d ! video/x-raw,format=NV12", opt.flip_method);
  desc += buf;
  if (opt.record_dir.empty()) {
    desc += " ! appsink name=sink max-buffers=2 drop=true sync=false emit-signals=false";
  } else {
    // tee: detector branch (drops when slow, so it never stalls) and a recording branch that must
    // not drop (deep queue) so video frame N always matches row N of video_frames.csv.
    std::snprintf(buf, sizeof(buf),
                  " ! tee name=t "
                  "t. ! queue max-size-buffers=2 leaky=downstream ! appsink name=sink max-buffers=2 drop=true sync=false emit-signals=false "
                  "t. ! queue max-size-buffers=90 max-size-bytes=0 max-size-time=0 ! identity name=rec_tap ! "
                  "nvvidconv ! video/x-raw(memory:NVMM),format=NV12 ! nvv4l2h264enc bitrate=%d insert-sps-pps=true iframeinterval=30 ! "
                  "h264parse ! mpegtsmux ! filesink location=%s/video.ts sync=false",
                  opt.record_bitrate, opt.record_dir.c_str());
    desc += buf;
  }
  impl_->desc = desc;
  const char* desc_c = desc.c_str();
  GError* err = nullptr;
  impl_->pipeline = gst_parse_launch(desc_c, &err);
  if (!impl_->pipeline) throw std::runtime_error(std::string("gst_parse_launch: ") + (err ? err->message : "?"));
  if (err) g_error_free(err);
  impl_->sink = gst_bin_get_by_name(GST_BIN(impl_->pipeline), "sink");
  if (!opt.stream_host.empty()) {
    impl_->stream_sink = gst_bin_get_by_name(GST_BIN(impl_->pipeline), "stream_sink");
    Impl* im = impl_.get();
    im->stream_thread = std::thread([im] {
      int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
      sockaddr_storage addr{};
      socklen_t alen = 0;
      int64_t next_resolve = 0;
      while (!im->stream_stop) {
        GstSample* smp = gst_app_sink_try_pull_sample(GST_APP_SINK(im->stream_sink), 200 * GST_MSECOND);
        if (!smp) continue;
        if (alen == 0 && MonoNowNs() >= next_resolve) {  // resolve lazily and retry: DNS/route may be down at start
          addrinfo hints{};
          hints.ai_family = AF_INET;
          hints.ai_socktype = SOCK_DGRAM;
          addrinfo* res = nullptr;
          if (getaddrinfo(im->opt.stream_host.c_str(), std::to_string(im->opt.stream_port).c_str(), &hints, &res) == 0 && res) {
            std::memcpy(&addr, res->ai_addr, res->ai_addrlen);
            alen = res->ai_addrlen;
            freeaddrinfo(res);
          } else {
            next_resolve = MonoNowNs() + 3'000'000'000LL;
          }
        }
        GstBuffer* b = gst_sample_get_buffer(smp);
        GstMapInfo mi;
        if (b && alen > 0 && fd >= 0 && gst_buffer_map(b, &mi, GST_MAP_READ)) {
          if (::sendto(fd, mi.data, mi.size, MSG_DONTWAIT, reinterpret_cast<sockaddr*>(&addr), alen) < 0) ++im->stream_errors;
          else ++im->stream_sent;
          gst_buffer_unmap(b, &mi);
        } else {
          ++im->stream_errors;
        }
        gst_sample_unref(smp);
      }
      if (fd >= 0) ::close(fd);
    });
  }
  if (!opt.record_dir.empty()) {
    impl_->rec_csv.open(opt.record_dir + "/video_frames.csv");
    impl_->rec_csv << "frame_idx,t_capture_ns,pts_ns\n";
    GstElement* tap = gst_bin_get_by_name(GST_BIN(impl_->pipeline), "rec_tap");
    GstPad* pad = gst_element_get_static_pad(tap, "src");
    gst_pad_add_probe(pad, GST_PAD_PROBE_TYPE_BUFFER,
                      [](GstPad*, GstPadProbeInfo* info, gpointer user) -> GstPadProbeReturn {
                        Impl* im = static_cast<Impl*>(user);
                        GstBuffer* b = GST_PAD_PROBE_INFO_BUFFER(info);
                        int64_t pts = GST_BUFFER_PTS_IS_VALID(b) ? int64_t(GST_BUFFER_PTS(b)) : 0;
                        int64_t mono = GST_BUFFER_PTS_IS_VALID(b) ? int64_t(gst_element_get_base_time(im->pipeline)) + pts : MonoNowNs();
                        int64_t now = MonoNowNs();
                        if (now - im->last_offset_refresh > 2'000'000'000LL) {
                          im->mono_to_real_ns = MonoToRealtimeOffsetNs();
                          im->last_offset_refresh = now;
                        }
                        int64_t t = mono + im->mono_to_real_ns - int64_t(im->opt.latency_ms * 1e6);
                        im->rec_csv << im->rec_frames++ << "," << t << "," << pts << "\n";
                        if (im->rec_frames % 30 == 0) im->rec_csv.flush();
                        return GST_PAD_PROBE_OK;
                      },
                      impl_.get(), nullptr);
    gst_object_unref(pad);
    gst_object_unref(tap);
  }
  impl_->mono_to_real_ns = MonoToRealtimeOffsetNs();  // before PLAYING: the record probe can fire on the first buffer
  impl_->last_offset_refresh = MonoNowNs();
  if (gst_element_set_state(impl_->pipeline, GST_STATE_PLAYING) == GST_STATE_CHANGE_FAILURE)
    throw std::runtime_error("camera pipeline failed to start: " + impl_->desc);
  // Wait for the first frame so a missing camera fails here, not silently later.
  GstState st;
  gst_element_get_state(impl_->pipeline, &st, nullptr, 5 * GST_SECOND);
  impl_->base_time_ns = int64_t(gst_element_get_base_time(impl_->pipeline));
  impl_->mono_to_real_ns = MonoToRealtimeOffsetNs();
  impl_->last_offset_refresh = MonoNowNs();
}

CameraSource::~CameraSource() {
  impl_->stream_stop = true;
  if (impl_->stream_thread.joinable()) impl_->stream_thread.join();
  if (impl_->stream_sink) gst_object_unref(impl_->stream_sink);
  if (impl_->pipeline) {
    if (!impl_->opt.record_dir.empty()) {  // let the encoder flush the tail of the video
      gst_element_send_event(impl_->pipeline, gst_event_new_eos());
      GstBus* bus = gst_element_get_bus(impl_->pipeline);
      GstMessage* m = gst_bus_timed_pop_filtered(bus, 3 * GST_SECOND, GstMessageType(GST_MESSAGE_EOS | GST_MESSAGE_ERROR));
      if (m) gst_message_unref(m);
      gst_object_unref(bus);
      impl_->rec_csv.flush();
    }
    gst_element_set_state(impl_->pipeline, GST_STATE_NULL);
    gst_object_unref(impl_->sink);
    gst_object_unref(impl_->pipeline);
  }
}

std::string CameraSource::Description() const { return impl_->desc; }

CameraStats CameraSource::Stats() const {
  CameraStats s = impl_->stats;
  s.stream_sent = impl_->stream_sent;
  s.stream_errors = impl_->stream_errors;
  if (s.frames) s.sensor_to_app_ms_mean = impl_->age_sum_ms / double(s.frames);
  return s;
}

bool CameraSource::Pull(Frame* f, int timeout_ms) {
  GstSample* sample = gst_app_sink_try_pull_sample(GST_APP_SINK(impl_->sink), GstClockTime(timeout_ms) * GST_MSECOND);
  if (!sample) return false;
  int64_t arrival_mono = MonoNowNs();
  GstBuffer* buf = gst_sample_get_buffer(sample);
  GstMapInfo info;
  if (!gst_buffer_map(buf, &info, GST_MAP_READ)) {
    gst_sample_unref(sample);
    return false;
  }
  std::shared_ptr<Mapped> mapped(new Mapped{sample, buf, info});

  GstCaps* caps = gst_sample_get_caps(sample);
  GstVideoInfo vi;
  if (!gst_video_info_from_caps(&vi, caps)) throw std::runtime_error("camera: bad caps");
  int w = GST_VIDEO_INFO_WIDTH(&vi), h = GST_VIDEO_INFO_HEIGHT(&vi);
  int y_stride = GST_VIDEO_INFO_PLANE_STRIDE(&vi, 0), uv_off = int(GST_VIDEO_INFO_PLANE_OFFSET(&vi, 1));
  int uv_stride = GST_VIDEO_INFO_PLANE_STRIDE(&vi, 1);
  if (GstVideoMeta* meta = gst_buffer_get_video_meta(buf)) {  // the buffer's own layout wins over the caps' default
    y_stride = meta->stride[0];
    uv_stride = meta->stride[1];
    uv_off = int(meta->offset[1]);
  }
  if (size_t(uv_off) + size_t(uv_stride) * (h / 2) > mapped->info.size) throw std::runtime_error("camera: NV12 buffer too small");

  // Capture time: nvarguscamerasrc stamps buffers with the sensor timestamp on the
  // pipeline clock (CLOCK_MONOTONIC). Sanity-check it against arrival; if it is
  // implausible fall back to arrival time (loses the pipeline-latency compensation).
  int64_t t_mono = -1;
  if (GST_BUFFER_PTS_IS_VALID(buf)) {
    int64_t cand = impl_->base_time_ns + int64_t(GST_BUFFER_PTS(buf));
    double age_ms = double(arrival_mono - cand) / 1e6;
    if (age_ms > -5 && age_ms < 500) {
      t_mono = cand;
      impl_->stats.sensor_clock_ok = true;
      impl_->age_sum_ms += age_ms;
    }
  }
  if (t_mono < 0) {
    t_mono = arrival_mono;
    impl_->stats.sensor_clock_ok = false;
  }
  if (arrival_mono - impl_->last_offset_refresh > 2'000'000'000LL) {  // track NTP slews of the realtime clock
    impl_->mono_to_real_ns = MonoToRealtimeOffsetNs();
    impl_->last_offset_refresh = arrival_mono;
  }
  // A timestamp jump of well over one frame period means frames were lost upstream.
  int64_t pts = int64_t(GST_BUFFER_PTS_IS_VALID(buf) ? GST_BUFFER_PTS(buf) : 0);
  if (impl_->last_pts_ns >= 0 && pts - impl_->last_pts_ns > int64_t(1.5e9 / impl_->opt.fps)) ++impl_->stats.gaps;
  impl_->last_pts_ns = pts;
  ++impl_->stats.frames;

  f->t_capture_ns = t_mono + impl_->mono_to_real_ns - int64_t(impl_->opt.latency_ms * 1e6);
  f->image.format = PixelFormat::kNv12Host;
  f->image.width = w;
  f->image.height = h;
  f->image.y = mapped->info.data;
  f->image.y_pitch = y_stride;
  f->image.uv = mapped->info.data + uv_off;
  f->image.uv_pitch = uv_stride;
  f->image.owner = mapped;  // unmaps + unrefs when the GPU stage drops it
  return true;
}
