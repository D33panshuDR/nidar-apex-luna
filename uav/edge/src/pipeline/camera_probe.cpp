// Checks the live camera: frame size/strides, rate, how old a frame is when we
// receive it (sensor timestamp -> app), and saves one frame as preview.png
// (NV12 -> RGB on the CPU) so orientation and colour can be eyeballed.
//   camera_probe [--width 1920 --height 1080 --fps 30 --flip 2 --frames 150 --out preview.png]
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <string>
#include <vector>

#include "camera_source.h"
#include "clock_map.h"
#include "png_write.h"

int main(int argc, char** argv) {
  CameraOptions o;
  int frames = 150;
  bool flip_set = false;
  std::string out = "preview.png";
  for (int i = 1; i + 1 < argc; i += 2) {
    std::string a = argv[i], v = argv[i + 1];
    if (a == "--width") o.width = std::stoi(v);
    else if (a == "--height") o.height = std::stoi(v);
    else if (a == "--fps") o.fps = std::stoi(v);
    else if (a == "--flip") { o.flip_method = std::stoi(v); flip_set = true; }
    else if (a == "--device") o.device = v;
    else if (a == "--format") o.format = v;
    else if (a == "--frames") frames = std::stoi(v);
    else if (a == "--max-exposure-ms") o.max_exposure_ms = std::stod(v);
    else if (a == "--out") out = v;
  }
  if (!o.device.empty() && !flip_set) o.flip_method = 0;
  try {
    CameraSource cam(o);
    std::printf("pipeline: %s\n", cam.Description().c_str());
    int64_t t0 = 0, last = 0;
    std::vector<double> dt, age;
    for (int n = 0; n < frames; ++n) {
      Frame f;
      if (!cam.Pull(&f, 5000)) { std::printf("timeout waiting for frame %d\n", n); return 1; }
      int64_t now = RosNowNs();
      if (n == 0) {
        t0 = now;
        std::printf("frame %dx%d  y_pitch=%d uv_pitch=%d uv_offset=%ld\n", f.image.width, f.image.height,
                    f.image.y_pitch, f.image.uv_pitch, long(f.image.uv - f.image.y));
      }
      if (n > 0) dt.push_back((f.t_capture_ns - last) / 1e6);
      age.push_back((now - f.t_capture_ns) / 1e6);
      last = f.t_capture_ns;
      if (n == frames - 1) {  // save the last frame (auto-exposure has settled)
        int w = f.image.width, h = f.image.height;
        std::vector<uint8_t> rgb;  // half size, BT.601 limited range
        rgb.reserve(size_t(w / 2) * (h / 2) * 3);
        for (int y = 0; y < h; y += 2)
          for (int x = 0; x < w; x += 2) {
            double Y = f.image.y[y * f.image.y_pitch + x];
            const uint8_t* uv = f.image.uv + (y / 2) * f.image.uv_pitch + (x & ~1);
            double U = uv[0] - 128, V = uv[1] - 128;
            Y = (Y - 16) * 1.164;
            auto c = [](double v) { return uint8_t(std::max(0.0, std::min(255.0, v))); };
            rgb.push_back(c(Y + 1.596 * V));
            rgb.push_back(c(Y - 0.392 * U - 0.813 * V));
            rgb.push_back(c(Y + 2.017 * U));
          }
        if (!WritePng(out, rgb, w / 2, h / 2)) { std::printf("cannot write %s\n", out.c_str()); return 1; }
      }
    }
    std::sort(dt.begin(), dt.end());
    std::sort(age.begin(), age.end());
    double span = (last - t0) / 1e9;
    CameraStats st = cam.Stats();
    std::printf("frames=%d  inter-frame dt ms: p50 %.2f p95 %.2f max %.2f  (=> %.1f fps)\n", frames,
                dt[dt.size() / 2], dt[size_t(dt.size() * 0.95)], dt.back(), 1000.0 / dt[dt.size() / 2]);
    std::printf("frame age on arrival ms: p50 %.1f p95 %.1f   sensor_clock_ok=%d  gaps=%llu  (span %.1fs)\n",
                age[age.size() / 2], age[size_t(age.size() * 0.95)], st.sensor_clock_ok,
                (unsigned long long)st.gaps, span);
    std::printf("saved %s\n", out.c_str());
  } catch (const std::exception& e) {
    std::printf("error: %s\n", e.what());
    return 1;
  }
  return 0;
}
