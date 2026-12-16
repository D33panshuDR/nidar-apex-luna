// Postprocessing for the YOLO-family output layouts covered by this
// binary. Each function's contract was verified empirically in Python
// first (core/adapters/*.py, see DECISIONS.md) before being ported here --
// this file must stay behaviorally identical to that Python logic, since
// its whole purpose is a faster/leaner re-implementation of the same math,
// not a reinterpretation of it.
#pragma once
#include <algorithm>
#include <cstdint>
#include <numeric>
#include <vector>

struct Detection {
  float x1, y1, x2, y2;
  float confidence;
  int class_id;
};

// Standard greedy NMS, IoU-based, per-class-agnostic (matches
// cv2.dnn.NMSBoxes' default behavior used throughout the Python adapters --
// class-aware NMS is not needed here since VisDrone/COCO detections rarely
// overlap across unrelated classes enough to matter, and none of the
// Python adapters this ports use class-aware NMS either).
inline std::vector<Detection> NonMaxSuppression(std::vector<Detection> dets, float iou_thres) {
  std::sort(dets.begin(), dets.end(),
            [](const Detection& a, const Detection& b) { return a.confidence > b.confidence; });
  std::vector<bool> suppressed(dets.size(), false);
  std::vector<Detection> keep;
  for (size_t i = 0; i < dets.size(); ++i) {
    if (suppressed[i]) continue;
    keep.push_back(dets[i]);
    for (size_t j = i + 1; j < dets.size(); ++j) {
      if (suppressed[j]) continue;
      float xx1 = std::max(dets[i].x1, dets[j].x1);
      float yy1 = std::max(dets[i].y1, dets[j].y1);
      float xx2 = std::min(dets[i].x2, dets[j].x2);
      float yy2 = std::min(dets[i].y2, dets[j].y2);
      float inter = std::max(0.0f, xx2 - xx1) * std::max(0.0f, yy2 - yy1);
      float area_i = (dets[i].x2 - dets[i].x1) * (dets[i].y2 - dets[i].y1);
      float area_j = (dets[j].x2 - dets[j].x1) * (dets[j].y2 - dets[j].y1);
      float iou = inter / (area_i + area_j - inter + 1e-9f);
      if (iou > iou_thres) suppressed[j] = true;
    }
  }
  return keep;
}

inline void Unletterbox(Detection& d, float scale, float pad_x, float pad_y) {
  d.x1 = (d.x1 - pad_x) / scale;
  d.x2 = (d.x2 - pad_x) / scale;
  d.y1 = (d.y1 - pad_y) / scale;
  d.y2 = (d.y2 - pad_y) / scale;
}

// "ultralytics_raw": data shape (4+num_classes, num_anchors), cxcywh,
// direct per-class confidence (no separate objectness). Matches
// core/adapters/yolo_ultralytics.py:postprocess(). Covers: stock
// YOLOv8/11/26, and every VisDrone-finetuned Ultralytics checkpoint on the
// leaderboard (visdrone-yolov26l, visdrone-yolov8x, visdrone-yolov8{l,m,s}
// -mshamrai, visdrone-yolov11s, visdrone-yolov12s-jadenvr,
// visdrone-yolov8-mahadih534).
inline std::vector<Detection> DecodeUltralyticsRaw(const float* data, int64_t num_channels,
                                                    int64_t num_anchors, float conf_thres,
                                                    float iou_thres, float scale, float pad_x,
                                                    float pad_y) {
  int num_classes = static_cast<int>(num_channels - 4);
  std::vector<Detection> dets;
  for (int64_t a = 0; a < num_anchors; ++a) {
    float cx = data[0 * num_anchors + a];
    float cy = data[1 * num_anchors + a];
    float w = data[2 * num_anchors + a];
    float h = data[3 * num_anchors + a];
    int best_cls = 0;
    float best_score = -1.0f;
    for (int c = 0; c < num_classes; ++c) {
      float s = data[(4 + c) * num_anchors + a];
      if (s > best_score) {
        best_score = s;
        best_cls = c;
      }
    }
    if (best_score < conf_thres) continue;
    Detection d{cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2, best_score, best_cls};
    dets.push_back(d);
  }
  auto kept = NonMaxSuppression(std::move(dets), iou_thres);
  for (auto& d : kept) Unletterbox(d, scale, pad_x, pad_y);
  return kept;
}

// "yolov7_raw": data shape (num_anchors, 5+num_classes) -- NOT transposed
// -- with a separate objectness score at column 4, confidence =
// objectness * class_score. Matches
// core/adapters/leaf_yolo_adapter.py:postprocess(). Covers LEAF-YOLO-s/n.
inline std::vector<Detection> DecodeYoloV7Raw(const float* data, int64_t num_anchors,
                                               int64_t stride, float conf_thres, float iou_thres,
                                               float scale, float pad_x, float pad_y) {
  int num_classes = static_cast<int>(stride - 5);
  std::vector<Detection> dets;
  for (int64_t a = 0; a < num_anchors; ++a) {
    const float* row = data + a * stride;
    float cx = row[0], cy = row[1], w = row[2], h = row[3], obj = row[4];
    int best_cls = 0;
    float best_score = -1.0f;
    for (int c = 0; c < num_classes; ++c) {
      float s = row[5 + c];
      if (s > best_score) {
        best_score = s;
        best_cls = c;
      }
    }
    float conf = obj * best_score;
    if (conf < conf_thres) continue;
    dets.push_back({cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2, conf, best_cls});
  }
  auto kept = NonMaxSuppression(std::move(dets), iou_thres);
  for (auto& d : kept) Unletterbox(d, scale, pad_x, pad_y);
  return kept;
}

// "ultralytics_e2e": data shape (num_queries, 6) = [x1,y1,x2,y2,conf,cls],
// already final (YOLO26's native end-to-end/NMS-free head) -- no NMS
// needed, just a confidence filter + unletterbox. Matches
// core/adapters/yolo_ultralytics.py:_postprocess_post_nms(). Covers
// visdrone-yolov26l (stock YOLO26 checkpoints use this path too, but none
// currently lead the board).
inline std::vector<Detection> DecodeUltralyticsE2E(const float* data, int64_t num_queries,
                                                    float conf_thres, float scale, float pad_x,
                                                    float pad_y) {
  std::vector<Detection> dets;
  for (int64_t i = 0; i < num_queries; ++i) {
    const float* row = data + i * 6;
    float conf = row[4];
    if (conf < conf_thres) continue;
    Detection d{row[0], row[1], row[2], row[3], conf, static_cast<int>(row[5])};
    Unletterbox(d, scale, pad_x, pad_y);
    dets.push_back(d);
  }
  return dets;
}

// "libreyolo_raw": data shape (4+num_classes, num_anchors), transposed like
// ultralytics_raw, but boxes are already **xyxy** (not cxcywh), and the
// letterbox is top-left-anchored (pad_x=pad_y=0 upstream). Matches
// core/adapters/libreyolo_adapter.py:postprocess().
inline std::vector<Detection> DecodeLibreYoloRaw(const float* data, int64_t num_channels,
                                                  int64_t num_anchors, float conf_thres,
                                                  float iou_thres, float scale, float pad_x,
                                                  float pad_y) {
  int num_classes = static_cast<int>(num_channels - 4);
  std::vector<Detection> dets;
  for (int64_t a = 0; a < num_anchors; ++a) {
    float x1 = data[0 * num_anchors + a];
    float y1 = data[1 * num_anchors + a];
    float x2 = data[2 * num_anchors + a];
    float y2 = data[3 * num_anchors + a];
    int best_cls = 0;
    float best_score = -1.0f;
    for (int c = 0; c < num_classes; ++c) {
      float s = data[(4 + c) * num_anchors + a];
      if (s > best_score) {
        best_score = s;
        best_cls = c;
      }
    }
    if (best_score < conf_thres) continue;
    dets.push_back({x1, y1, x2, y2, best_score, best_cls});
  }
  auto kept = NonMaxSuppression(std::move(dets), iou_thres);
  for (auto& d : kept) Unletterbox(d, scale, pad_x, pad_y);
  return kept;
}
