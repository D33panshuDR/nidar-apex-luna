// Host-side declarations for the CUDA kernels in gpu_kernels.cu.
// Kept C++14 / CUDA 10.2 compatible (Jetson Nano: JetPack 4.6, sm_53).
#pragma once
#include <cuda_runtime_api.h>

#include <cstdint>

// Letterbox geometry: source image (src_w x src_h) is resized to
// (new_w x new_h) and placed at (x0, y0) inside the model input
// (dst_w x dst_h); the rest is filled with gray 114 (Ultralytics/YOLOv7).
struct LetterboxGeom {
  int src_w, src_h, dst_w, dst_h, new_w, new_h, x0, y0;
  float scale, pad_x, pad_y;  // for un-letterboxing boxes later
};

// Same rounding as core/adapters/yolo_ultralytics.py:_preprocess and
// edge/src/preprocess.h, generalised to a non-square model input.
LetterboxGeom MakeLetterbox(int src_w, int src_h, int dst_w, int dst_h, bool center);

// Packed RGB8 (device memory, pitch in bytes) -> planar float RGB / 255 (NCHW, N=1).
void LetterboxRgb8ToChw(const uint8_t* src, int src_pitch, const LetterboxGeom& g, float* dst,
                        cudaStream_t stream);

// NV12 (device-accessible Y and UV planes) -> planar float RGB / 255.
// full_range: false = BT.601 limited (16-235, NvBuffer NV12 default), true = BT.601 full (NV12_ER).
void LetterboxNv12ToChw(const uint8_t* y, int y_pitch, const uint8_t* uv, int uv_pitch,
                        const LetterboxGeom& g, bool full_range, float* dst, cudaStream_t stream);

#include "candidate.h"

// Scans the raw (num_anchors x stride) output, stride = 5 + num_classes,
// conf = objectness * best class score, keeps conf >= conf_thres. Writes up
// to `cap` candidates and the total count (may exceed cap) to *count.
// *count must be zeroed on the same stream first (done inside).
void DecodeYoloV7Candidates(const float* out, int num_anchors, int stride, float conf_thres,
                            Candidate* cands, int* count, int cap, cudaStream_t stream);
