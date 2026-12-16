// One raw-output row above the confidence threshold, in model-input pixels,
// xyxy. Written by the GPU decode kernel, consumed by NMS on the CPU.
#pragma once

struct Candidate {
  float x1, y1, x2, y2, conf;
  int cls;
  int anchor;  // output row index, used as a deterministic NMS tie-break
};
