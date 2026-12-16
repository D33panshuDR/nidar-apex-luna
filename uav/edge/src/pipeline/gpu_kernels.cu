#include <cmath>

#include "gpu_kernels.h"

LetterboxGeom MakeLetterbox(int src_w, int src_h, int dst_w, int dst_h, bool center) {
  LetterboxGeom g;
  g.src_w = src_w;
  g.src_h = src_h;
  g.dst_w = dst_w;
  g.dst_h = dst_h;
  g.scale = std::fmin(float(dst_h) / src_h, float(dst_w) / src_w);
  g.new_w = int(std::round(src_w * g.scale));
  g.new_h = int(std::round(src_h * g.scale));
  g.pad_x = center ? (dst_w - g.new_w) / 2.0f : 0.0f;
  g.pad_y = center ? (dst_h - g.new_h) / 2.0f : 0.0f;
  g.x0 = int(std::round(g.pad_x));
  g.y0 = int(std::round(g.pad_y));
  return g;
}

namespace {

// cv2.INTER_LINEAR source coordinate: half-pixel centres, clamped at edges.
__device__ __forceinline__ void SrcCoord(int d, float inv_scale, int n, int* i0, int* i1, float* a) {
  float s = (d + 0.5f) * inv_scale - 0.5f;
  int i = int(floorf(s));
  float f = s - i;
  if (i < 0) {
    i = 0;
    f = 0.f;
  }
  if (i >= n - 1) {
    i = n - 1;
    f = 0.f;
  }
  *i0 = i;
  *i1 = i < n - 1 ? i + 1 : i;
  *a = f;
}

__device__ __forceinline__ float Bilerp(float v00, float v01, float v10, float v11, float ax, float ay) {
  float top = v00 + (v01 - v00) * ax;
  float bot = v10 + (v11 - v10) * ax;
  return top + (bot - top) * ay;
}

struct Rgb8Sampler {
  const uint8_t* src;
  int pitch;
  __device__ void Sample(int x0, int x1, float ax, int y0, int y1, float ay, float rgb[3]) const {
    const uint8_t* r0 = src + y0 * pitch;
    const uint8_t* r1 = src + y1 * pitch;
    for (int c = 0; c < 3; ++c) {
      rgb[c] = Bilerp(r0[x0 * 3 + c], r0[x1 * 3 + c], r1[x0 * 3 + c], r1[x1 * 3 + c], ax, ay);
    }
  }
};

struct Nv12Sampler {
  const uint8_t *y, *uv;
  int y_pitch, uv_pitch, w, h;
  bool full_range;
  __device__ void Sample(int x0, int x1, float ax, int y0, int y1, float ay, float rgb[3]) const {
    float Y = Bilerp(y[y0 * y_pitch + x0], y[y0 * y_pitch + x1], y[y1 * y_pitch + x0],
                     y[y1 * y_pitch + x1], ax, ay);
    // Chroma at half resolution: nearest chroma sample of the luma position.
    int cx = min(x0 >> 1, (w >> 1) - 1), cy = min(y0 >> 1, (h >> 1) - 1);
    const uint8_t* c = uv + cy * uv_pitch + cx * 2;
    float U = c[0] - 128.f, V = c[1] - 128.f;
    float r, g, b;
    if (full_range) {
      r = Y + 1.402f * V;
      g = Y - 0.344136f * U - 0.714136f * V;
      b = Y + 1.772f * U;
    } else {
      float yy = 1.164383f * (Y - 16.f);
      r = yy + 1.596027f * V;
      g = yy - 0.391762f * U - 0.812968f * V;
      b = yy + 2.017232f * U;
    }
    rgb[0] = fminf(fmaxf(r, 0.f), 255.f);
    rgb[1] = fminf(fmaxf(g, 0.f), 255.f);
    rgb[2] = fminf(fmaxf(b, 0.f), 255.f);
  }
};

template <typename Sampler>
__global__ void LetterboxKernel(Sampler s, LetterboxGeom g, float* dst) {
  int x = blockIdx.x * blockDim.x + threadIdx.x;
  int y = blockIdx.y * blockDim.y + threadIdx.y;
  if (x >= g.dst_w || y >= g.dst_h) return;
  int plane = g.dst_w * g.dst_h;
  int o = y * g.dst_w + x;
  int cx = x - g.x0, cy = y - g.y0;
  float rgb[3];
  if (cx < 0 || cy < 0 || cx >= g.new_w || cy >= g.new_h) {
    rgb[0] = rgb[1] = rgb[2] = 114.f;
  } else {
    int x0, x1, y0, y1;
    float ax, ay;
    SrcCoord(cx, float(g.src_w) / g.new_w, g.src_w, &x0, &x1, &ax);
    SrcCoord(cy, float(g.src_h) / g.new_h, g.src_h, &y0, &y1, &ay);
    s.Sample(x0, x1, ax, y0, y1, ay, rgb);
  }
  const float k = 1.f / 255.f;
  dst[o] = rgb[0] * k;
  dst[plane + o] = rgb[1] * k;
  dst[2 * plane + o] = rgb[2] * k;
}

__global__ void DecodeKernel(const float* out, int num_anchors, int stride, float conf_thres,
                             Candidate* cands, int* count, int cap) {
  int a = blockIdx.x * blockDim.x + threadIdx.x;
  if (a >= num_anchors) return;
  const float* row = out + size_t(a) * stride;
  float obj = row[4];
  if (obj < conf_thres) return;  // class scores are sigmoids <= 1, so conf <= obj
  int best = 0;
  float best_s = -1.f;
  for (int c = 5; c < stride; ++c) {
    float s = row[c];
    if (s > best_s) {
      best_s = s;
      best = c - 5;
    }
  }
  float conf = obj * best_s;
  if (conf < conf_thres) return;
  int i = atomicAdd(count, 1);
  if (i >= cap) return;
  float cx = row[0], cy = row[1], w = row[2], h = row[3];
  cands[i] = Candidate{cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2, conf, best, a};
}

dim3 Grid2D(int w, int h, dim3 b) { return dim3((w + b.x - 1) / b.x, (h + b.y - 1) / b.y); }

}  // namespace

void LetterboxRgb8ToChw(const uint8_t* src, int src_pitch, const LetterboxGeom& g, float* dst,
                        cudaStream_t stream) {
  dim3 b(32, 8);
  LetterboxKernel<<<Grid2D(g.dst_w, g.dst_h, b), b, 0, stream>>>(Rgb8Sampler{src, src_pitch}, g, dst);
}

void LetterboxNv12ToChw(const uint8_t* y, int y_pitch, const uint8_t* uv, int uv_pitch,
                        const LetterboxGeom& g, bool full_range, float* dst, cudaStream_t stream) {
  dim3 b(32, 8);
  Nv12Sampler s{y, uv, y_pitch, uv_pitch, g.src_w, g.src_h, full_range};
  LetterboxKernel<<<Grid2D(g.dst_w, g.dst_h, b), b, 0, stream>>>(s, g, dst);
}

void DecodeYoloV7Candidates(const float* out, int num_anchors, int stride, float conf_thres,
                            Candidate* cands, int* count, int cap, cudaStream_t stream) {
  cudaMemsetAsync(count, 0, sizeof(int), stream);
  int b = 256;
  DecodeKernel<<<(num_anchors + b - 1) / b, b, 0, stream>>>(out, num_anchors, stride, conf_thres,
                                                            cands, count, cap);
}
