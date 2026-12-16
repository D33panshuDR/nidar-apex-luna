// CLI arg parsing, image-directory iteration, timing/RSS stats, and JSON
// output shared between the ONNX Runtime backend (main.cpp, portable --
// x86_64 dev workstation, any device with a recent-enough OS) and the
// TensorRT backend (main_trt.cpp, Jetson-specific -- JetPack's TensorRT
// 8.2/CUDA 10.2 predates what modern onnxruntime builds require). Adding a
// new model to either backend is a leaderboard.json entry, not new C++.
// Deliberately avoids <filesystem>: GCC 7.5 (Jetson JetPack's toolchain)
// only ever had experimental filesystem support, not the standardized
// C++17 header -- POSIX dirent.h + manual path string handling is portable
// to every target this project builds for, old embedded toolchains
// included, without needing per-device #ifdefs.
#pragma once
#include <dirent.h>

#include <algorithm>
#include <chrono>
#include <cstring>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "json.hpp"
#include "postprocess.h"
#include "preprocess.h"

using json = nlohmann::json;

// Basename without directory or extension, e.g. "/a/b/0001.jpg" -> "0001".
inline std::string StemOf(const std::string& path) {
  size_t slash = path.find_last_of('/');
  std::string base = (slash == std::string::npos) ? path : path.substr(slash + 1);
  size_t dot = base.find_last_of('.');
  return (dot == std::string::npos) ? base : base.substr(0, dot);
}

inline bool HasExtension(const std::string& path, const char* ext) {
  size_t n = std::strlen(ext);
  return path.size() >= n && path.compare(path.size() - n, n, ext) == 0;
}

struct Args {
  std::string model_path;
  std::string images_dir;
  std::string output_path;
  std::string format = "ultralytics_raw";
  int input_size = 640;
  float conf_thres = 0.25f;
  float iou_thres = 0.45f;
  std::string letterbox = "center";      // center | topleft
  std::string normalize = "scale_only";  // scale_only | imagenet
  bool use_cuda = false;                 // ONNX Runtime backend only
};

inline Args ParseArgs(int argc, char** argv, const std::string& usage_extra = "") {
  Args a;
  for (int i = 1; i < argc; ++i) {
    std::string arg = argv[i];
    auto next = [&]() -> std::string {
      if (i + 1 >= argc) throw std::runtime_error("missing value for " + arg);
      return argv[++i];
    };
    if (arg == "--model") a.model_path = next();
    else if (arg == "--images-dir") a.images_dir = next();
    else if (arg == "--output") a.output_path = next();
    else if (arg == "--format") a.format = next();
    else if (arg == "--input-size") a.input_size = std::stoi(next());
    else if (arg == "--conf") a.conf_thres = std::stof(next());
    else if (arg == "--iou") a.iou_thres = std::stof(next());
    else if (arg == "--letterbox") a.letterbox = next();
    else if (arg == "--normalize") a.normalize = next();
    else if (arg == "--cuda") a.use_cuda = true;
    else throw std::runtime_error("unknown arg: " + arg);
  }
  if (a.model_path.empty() || a.images_dir.empty() || a.output_path.empty()) {
    throw std::runtime_error(
        "usage: --model M[.onnx|.engine] --images-dir DIR --output preds.json "
        "[--format ultralytics_raw|ultralytics_e2e|yolov7_raw|libreyolo_raw] "
        "[--input-size 640] [--conf 0.25] [--iou 0.45] "
        "[--letterbox center|topleft] [--normalize scale_only|imagenet]" +
        usage_extra);
  }
  return a;
}

inline long PeakRssKb() {
  std::ifstream status("/proc/self/status");
  std::string line;
  while (std::getline(status, line)) {
    if (line.rfind("VmHWM:", 0) == 0) return std::stol(line.substr(6));
  }
  return -1;
}

inline std::vector<std::string> ListImages(const std::string& dir) {
  std::vector<std::string> paths;
  DIR* d = opendir(dir.c_str());
  if (!d) throw std::runtime_error("Cannot open images directory: " + dir);
  struct dirent* entry;
  while ((entry = readdir(d)) != nullptr) {
    std::string name = entry->d_name;
    if (HasExtension(name, ".jpg") || HasExtension(name, ".jpeg")) {
      paths.push_back(dir + "/" + name);
    }
  }
  closedir(d);
  std::sort(paths.begin(), paths.end());
  return paths;
}

inline std::vector<Detection> Decode(const Args& args, const float* out_data,
                                      const std::vector<int64_t>& out_shape, float scale,
                                      float pad_x, float pad_y) {
  if (args.format == "ultralytics_raw") {
    return DecodeUltralyticsRaw(out_data, out_shape[1], out_shape[2], args.conf_thres,
                                 args.iou_thres, scale, pad_x, pad_y);
  } else if (args.format == "ultralytics_e2e") {
    return DecodeUltralyticsE2E(out_data, out_shape[1], args.conf_thres, scale, pad_x, pad_y);
  } else if (args.format == "yolov7_raw") {
    return DecodeYoloV7Raw(out_data, out_shape[1], out_shape[2], args.conf_thres, args.iou_thres,
                            scale, pad_x, pad_y);
  } else if (args.format == "libreyolo_raw") {
    return DecodeLibreYoloRaw(out_data, out_shape[1], out_shape[2], args.conf_thres,
                               args.iou_thres, scale, pad_x, pad_y);
  }
  throw std::runtime_error("Unknown format: " + args.format);
}

// Writes the final JSON report. extra_fields lets each backend attach its
// own metadata (e.g. "backend":"tensorrt", precision used, fell_back_to_cpu).
inline void WriteReport(const Args& args, const json& predictions, size_t num_images,
                         double fps_cold, double fps_steady, const json& extra_fields) {
  json out;
  out["predictions"] = predictions;
  out["num_images"] = num_images;
  out["fps_cold"] = fps_cold;
  out["fps_steady"] = fps_steady;
  out["peak_rss_mb"] = PeakRssKb() / 1024.0;
  out["format"] = args.format;
  out["model_path"] = args.model_path;
  for (auto& [k, v] : extra_fields.items()) out[k] = v;

  std::ofstream ofs(args.output_path);
  ofs << out.dump(2);
  std::cerr << "Wrote " << args.output_path << " (" << num_images << " images, " << fps_steady
            << " FPS steady)\n";
}

struct TimingSplit {
  double fps_cold, fps_steady;
};

inline TimingSplit SplitColdSteady(const std::vector<double>& frame_times_s) {
  size_t warmup_n = std::max<size_t>(1, std::min<size_t>(5, frame_times_s.size() / 10));
  double cold_sum = 0, steady_sum = 0;
  for (size_t i = 0; i < warmup_n; ++i) cold_sum += frame_times_s[i];
  size_t steady_n = frame_times_s.size() - warmup_n;
  for (size_t i = warmup_n; i < frame_times_s.size(); ++i) steady_sum += frame_times_s[i];
  if (steady_n == 0) {
    steady_sum = cold_sum;
    steady_n = warmup_n;
  }
  return {warmup_n / cold_sum, steady_n / steady_sum};
}
