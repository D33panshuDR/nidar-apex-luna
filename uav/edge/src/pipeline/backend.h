// Inference backend: a model whose input and output live in device memory,
// run asynchronously on a caller-owned CUDA stream. The GPU stage writes
// the preprocessed frame straight into InputDevice() and decodes straight
// from OutputDevice(), so no tensor ever round-trips through host memory.
//   TensorRT    (.engine): Jetson, the deployment path.
//   ONNX Runtime (.onnx) : CUDA EP, for the x86 dev PC (no TensorRT there).
#pragma once
#include <cuda_runtime_api.h>

#include <memory>
#include <string>

class InferBackend {
 public:
  virtual ~InferBackend() = default;
  virtual const char* Name() const = 0;
  int InputW() const { return in_w_; }
  int InputH() const { return in_h_; }
  int NumAnchors() const { return num_anchors_; }
  int Stride() const { return stride_; }  // 5 + num_classes (YOLOv7 raw layout)
  float* InputDevice() const { return d_in_; }
  const float* OutputDevice() const { return d_out_; }
  // Queues one inference on `stream` (the stream given at construction).
  virtual void Enqueue() = 0;

 protected:
  int in_w_ = 0, in_h_ = 0, num_anchors_ = 0, stride_ = 0;
  float* d_in_ = nullptr;
  float* d_out_ = nullptr;
};

std::unique_ptr<InferBackend> MakeTrtBackend(const std::string& engine_path, cudaStream_t stream);
std::unique_ptr<InferBackend> MakeOrtBackend(const std::string& onnx_path, cudaStream_t stream);
