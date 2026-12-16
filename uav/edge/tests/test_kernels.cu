// GPU kernels vs straightforward CPU references of the same math.
// Exit code 0 = pass.
#include <cuda_runtime_api.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

#include "../src/pipeline/gpu_kernels.h"

static int failures = 0;
#define CHECK(c)                                                           \
  do {                                                                     \
    if (!(c)) {                                                            \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);             \
      ++failures;                                                          \
    }                                                                      \
  } while (0)

static void SrcCoord(int d, float inv, int n, int* i0, int* i1, float* a) {
  float s = (d + 0.5f) * inv - 0.5f;
  int i = int(std::floor(s));
  float f = s - i;
  if (i < 0) { i = 0; f = 0; }
  if (i >= n - 1) { i = n - 1; f = 0; }
  *i0 = i;
  *i1 = i < n - 1 ? i + 1 : i;
  *a = f;
}

// CPU reference: letterbox of an image given by a per-pixel RGB sampler.
template <typename F>
static std::vector<float> RefLetterbox(const LetterboxGeom& g, F rgb_at) {
  std::vector<float> out(size_t(3) * g.dst_w * g.dst_h);
  size_t plane = size_t(g.dst_w) * g.dst_h;
  for (int y = 0; y < g.dst_h; ++y)
    for (int x = 0; x < g.dst_w; ++x) {
      float v[3] = {114, 114, 114};
      int cx = x - g.x0, cy = y - g.y0;
      if (cx >= 0 && cy >= 0 && cx < g.new_w && cy < g.new_h) {
        int x0, x1, y0, y1;
        float ax, ay;
        SrcCoord(cx, float(g.src_w) / g.new_w, g.src_w, &x0, &x1, &ax);
        SrcCoord(cy, float(g.src_h) / g.new_h, g.src_h, &y0, &y1, &ay);
        rgb_at(x0, x1, ax, y0, y1, ay, v);
      }
      for (int c = 0; c < 3; ++c) out[c * plane + size_t(y) * g.dst_w + x] = v[c] / 255.f;
    }
  return out;
}

static float Lerp2(float a, float b, float c, float d, float ax, float ay) {
  float t = a + (b - a) * ax, u = c + (d - c) * ax;
  return t + (u - t) * ay;
}

static double MaxDiff(const std::vector<float>& a, const std::vector<float>& b) {
  double m = 0;
  for (size_t i = 0; i < a.size(); ++i) m = std::max(m, double(std::fabs(a[i] - b[i])));
  return m;
}

int main() {
  std::mt19937 rng(7);
  cudaStream_t s;
  cudaStreamCreate(&s);

  // --- RGB letterbox, several shapes incl. the VisDrone sizes and portrait ---
  int shapes[][4] = {{1360, 765, 640, 384}, {1920, 1080, 640, 384}, {960, 540, 640, 640},
                     {1456, 1088, 640, 480}, {500, 900, 640, 384}, {641, 383, 640, 384}};
  for (auto& sh : shapes) {
    int w = sh[0], h = sh[1];
    LetterboxGeom g = MakeLetterbox(w, h, sh[2], sh[3], true);
    std::vector<uint8_t> img(size_t(w) * h * 3);
    for (auto& p : img) p = uint8_t(rng() & 0xff);
    uint8_t* d_img;
    float* d_out;
    cudaMalloc(&d_img, img.size());
    cudaMalloc(&d_out, sizeof(float) * 3 * g.dst_w * g.dst_h);
    cudaMemcpy(d_img, img.data(), img.size(), cudaMemcpyHostToDevice);
    LetterboxRgb8ToChw(d_img, w * 3, g, d_out, s);
    std::vector<float> gpu(size_t(3) * g.dst_w * g.dst_h);
    cudaMemcpy(gpu.data(), d_out, gpu.size() * 4, cudaMemcpyDeviceToHost);
    auto ref = RefLetterbox(g, [&](int x0, int x1, float ax, int y0, int y1, float ay, float* v) {
      for (int c = 0; c < 3; ++c)
        v[c] = Lerp2(img[(size_t(y0) * w + x0) * 3 + c], img[(size_t(y0) * w + x1) * 3 + c],
                     img[(size_t(y1) * w + x0) * 3 + c], img[(size_t(y1) * w + x1) * 3 + c], ax, ay);
    });
    double d = MaxDiff(gpu, ref);
    std::printf("rgb %dx%d -> %dx%d (content %dx%d at %d,%d): max diff %.2e\n", w, h, g.dst_w,
                g.dst_h, g.new_w, g.new_h, g.x0, g.y0, d);
    CHECK(d < 1e-5);
    cudaFree(d_img);
    cudaFree(d_out);
  }

  // --- NV12 letterbox (pitched planes) vs CPU reference, both ranges ---
  for (int full = 0; full < 2; ++full) {
    int w = 1280, h = 720, pitch = 1536;
    std::vector<uint8_t> Y(size_t(pitch) * h), UV(size_t(pitch) * h / 2);
    for (auto& p : Y) p = uint8_t(rng() & 0xff);
    for (auto& p : UV) p = uint8_t(rng() & 0xff);
    LetterboxGeom g = MakeLetterbox(w, h, 640, 384, true);
    uint8_t *dY, *dUV;
    float* d_out;
    cudaMalloc(&dY, Y.size());
    cudaMalloc(&dUV, UV.size());
    cudaMalloc(&d_out, sizeof(float) * 3 * g.dst_w * g.dst_h);
    cudaMemcpy(dY, Y.data(), Y.size(), cudaMemcpyHostToDevice);
    cudaMemcpy(dUV, UV.data(), UV.size(), cudaMemcpyHostToDevice);
    LetterboxNv12ToChw(dY, pitch, dUV, pitch, g, full, d_out, s);
    std::vector<float> gpu(size_t(3) * g.dst_w * g.dst_h);
    cudaMemcpy(gpu.data(), d_out, gpu.size() * 4, cudaMemcpyDeviceToHost);
    auto ref = RefLetterbox(g, [&](int x0, int x1, float ax, int y0, int y1, float ay, float* v) {
      float y = Lerp2(Y[size_t(y0) * pitch + x0], Y[size_t(y0) * pitch + x1],
                      Y[size_t(y1) * pitch + x0], Y[size_t(y1) * pitch + x1], ax, ay);
      const uint8_t* c = &UV[size_t(std::min(y0 / 2, h / 2 - 1)) * pitch + std::min(x0 / 2, w / 2 - 1) * 2];
      float U = c[0] - 128.f, V = c[1] - 128.f, r, gg, b;
      if (full) {
        r = y + 1.402f * V; gg = y - 0.344136f * U - 0.714136f * V; b = y + 1.772f * U;
      } else {
        float yy = 1.164383f * (y - 16.f);
        r = yy + 1.596027f * V; gg = yy - 0.391762f * U - 0.812968f * V; b = yy + 2.017232f * U;
      }
      v[0] = std::min(std::max(r, 0.f), 255.f);
      v[1] = std::min(std::max(gg, 0.f), 255.f);
      v[2] = std::min(std::max(b, 0.f), 255.f);
    });
    double d = MaxDiff(gpu, ref);
    std::printf("nv12 %s range: max diff %.2e\n", full ? "full" : "limited", d);
    CHECK(d < 1e-4);
    cudaFree(dY);
    cudaFree(dUV);
    cudaFree(d_out);
  }

  // --- candidate decode vs CPU ---
  {
    int n = 102000, stride = 15;
    float thr = 0.25f;
    std::vector<float> out(size_t(n) * stride);
    std::uniform_real_distribution<float> u(0, 1);
    for (int a = 0; a < n; ++a) {
      float* r = &out[size_t(a) * stride];
      r[0] = u(rng) * 640; r[1] = u(rng) * 384; r[2] = u(rng) * 50; r[3] = u(rng) * 50;
      r[4] = std::pow(u(rng), 6.f);  // mostly low objectness, like a real head
      for (int c = 5; c < stride; ++c) r[c] = u(rng);
    }
    std::vector<int> ref;
    for (int a = 0; a < n; ++a) {
      const float* r = &out[size_t(a) * stride];
      float best = -1;
      for (int c = 5; c < stride; ++c) best = std::max(best, r[c]);
      if (r[4] * best >= thr) ref.push_back(a);
    }
    float* d_out;
    cudaMalloc(&d_out, out.size() * 4);
    cudaMemcpy(d_out, out.data(), out.size() * 4, cudaMemcpyHostToDevice);
    int cap = 1 << 16;
    Candidate* d_c;
    int* d_n;
    cudaMalloc(&d_c, sizeof(Candidate) * cap);
    cudaMalloc(&d_n, sizeof(int));
    DecodeYoloV7Candidates(d_out, n, stride, thr, d_c, d_n, cap, s);
    int got_n;
    cudaMemcpy(&got_n, d_n, 4, cudaMemcpyDeviceToHost);
    std::vector<Candidate> got(got_n);
    cudaMemcpy(got.data(), d_c, sizeof(Candidate) * got_n, cudaMemcpyDeviceToHost);
    std::vector<int> ids;
    bool boxes_ok = true;
    for (auto& c : got) {
      ids.push_back(c.anchor);
      const float* r = &out[size_t(c.anchor) * stride];
      boxes_ok &= std::fabs(c.x1 - (r[0] - r[2] / 2)) < 1e-4f && std::fabs(c.y2 - (r[1] + r[3] / 2)) < 1e-4f;
    }
    std::sort(ids.begin(), ids.end());
    std::printf("decode: %d candidates (cpu %zu)\n", got_n, ref.size());
    CHECK(ids == ref);
    CHECK(boxes_ok);

    // Overflow: count reports the true total, buffer holds only `cap`.
    DecodeYoloV7Candidates(d_out, n, stride, thr, d_c, d_n, 10, s);
    cudaMemcpy(&got_n, d_n, 4, cudaMemcpyDeviceToHost);
    CHECK(got_n == int(ref.size()));
    cudaFree(d_out);
    cudaFree(d_c);
    cudaFree(d_n);
  }

  cudaError_t e = cudaDeviceSynchronize();
  CHECK(e == cudaSuccess);
  std::printf(failures ? "%d FAILED\n" : "all kernel tests passed\n", failures);
  return failures ? 1 : 0;
}
