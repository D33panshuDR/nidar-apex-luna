// Image loading + letterbox/resize + normalization for edge inference.
// Kept dependency-light (stb_image only, no OpenCV) so it builds cleanly on
// RAM/storage-constrained devices like RPi Zero 2W.
#pragma once
#include <algorithm>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

// Implementations are compiled once in stb_impl.cpp; here we only need the
// declarations (STB_IMAGE_IMPLEMENTATION/STB_IMAGE_RESIZE_IMPLEMENTATION
// must NOT be defined again in this translation unit).
#include "stb_image.h"
#include "stb_image_resize2.h"

enum class LetterboxAnchor { kCenter, kTopLeft };
enum class Normalize { kScaleOnly, kImageNet };

struct PreprocessResult {
  std::vector<float> chw;  // 1x3xHxW, RGB, already normalized
  int orig_w = 0, orig_h = 0;
  float scale = 1.0f;
  float pad_x = 0.0f, pad_y = 0.0f;
};

// Loads image_path, letterboxes to size x size, normalizes, returns CHW float blob.
inline PreprocessResult Preprocess(const std::string& image_path, int size,
                                    LetterboxAnchor anchor, Normalize norm) {
  int w, h, channels;
  unsigned char* data = stbi_load(image_path.c_str(), &w, &h, &channels, 3);
  if (!data) {
    throw std::runtime_error("Failed to load image: " + image_path);
  }

  float scale = std::min(static_cast<float>(size) / h, static_cast<float>(size) / w);
  int new_w = static_cast<int>(std::round(w * scale));
  int new_h = static_cast<int>(std::round(h * scale));

  std::vector<unsigned char> resized(static_cast<size_t>(new_w) * new_h * 3);
  stbir_resize_uint8_linear(data, w, h, 0, resized.data(), new_w, new_h, 0, STBIR_RGB);
  stbi_image_free(data);

  float pad_x = 0.0f, pad_y = 0.0f;
  if (anchor == LetterboxAnchor::kCenter) {
    pad_x = (size - new_w) / 2.0f;
    pad_y = (size - new_h) / 2.0f;
  }
  int x0 = static_cast<int>(std::round(pad_x));
  int y0 = static_cast<int>(std::round(pad_y));

  // 114-gray canvas (matches Ultralytics/YOLOv7 letterbox fill), RGB.
  std::vector<unsigned char> canvas(static_cast<size_t>(size) * size * 3, 114);
  for (int y = 0; y < new_h; ++y) {
    unsigned char* dst = canvas.data() + ((static_cast<size_t>(y + y0) * size) + x0) * 3;
    const unsigned char* src = resized.data() + static_cast<size_t>(y) * new_w * 3;
    std::copy(src, src + new_w * 3, dst);
  }

  static const float kImageNetMean[3] = {0.485f, 0.456f, 0.406f};
  static const float kImageNetStd[3] = {0.229f, 0.224f, 0.225f};

  PreprocessResult out;
  out.orig_w = w;
  out.orig_h = h;
  out.scale = scale;
  out.pad_x = pad_x;
  out.pad_y = pad_y;
  out.chw.resize(static_cast<size_t>(3) * size * size);
  size_t plane = static_cast<size_t>(size) * size;
  for (int y = 0; y < size; ++y) {
    for (int x = 0; x < size; ++x) {
      size_t px = (static_cast<size_t>(y) * size + x) * 3;
      for (int c = 0; c < 3; ++c) {
        float v = canvas[px + c] / 255.0f;
        if (norm == Normalize::kImageNet) {
          v = (v - kImageNetMean[c]) / kImageNetStd[c];
        }
        out.chw[static_cast<size_t>(c) * plane + y * size + x] = v;
      }
    }
  }
  return out;
}
