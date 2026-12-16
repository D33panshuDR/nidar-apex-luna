// ONNX Runtime CUDA-EP backend, dev PC only. Uses IoBinding on device
// buffers and runs on the pipeline's own stream (user_compute_stream), so
// the preprocessing kernel, the model and the decode kernel are queued on
// one stream with no host round-trip.
//
// Built against the repo's ORT 1.29 headers but run on the venv's
// onnxruntime-gpu 1.24.1 library (the only CUDA-enabled ORT on the PC). The
// C API table is append-only across versions, so pinning the table to the
// runtime's version (ORT_API_MANUAL_INIT) is safe as long as we only call
// functions that existed in 1.24 (all used here are years older).
#define ORT_API_MANUAL_INIT
#include <onnxruntime_cxx_api.h>

#include <stdexcept>
#include <vector>

#include "backend.h"

#ifndef NIDAR_ORT_RUNTIME_API
#define NIDAR_ORT_RUNTIME_API 24
#endif

namespace {

#define CK(expr)                                                                       \
  do {                                                                                 \
    cudaError_t e_ = (expr);                                                           \
    if (e_ != cudaSuccess) throw std::runtime_error(std::string(#expr) + ": " + cudaGetErrorString(e_)); \
  } while (0)

class OrtBackend : public InferBackend {
 public:
  OrtBackend(const std::string& path, cudaStream_t stream) {
    const OrtApi* api = OrtGetApiBase()->GetApi(NIDAR_ORT_RUNTIME_API);
    if (!api) throw std::runtime_error("onnxruntime library does not provide API version " +
                                       std::to_string(NIDAR_ORT_RUNTIME_API));
    Ort::InitApi(api);
    env_.reset(new Ort::Env(ORT_LOGGING_LEVEL_WARNING, "nidar_pipeline"));

    Ort::SessionOptions so;
    so.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
    OrtCUDAProviderOptionsV2* cuda = nullptr;
    Ort::ThrowOnError(api->CreateCUDAProviderOptions(&cuda));
    const char* keys[] = {"has_user_compute_stream", "cudnn_conv_algo_search"};
    const char* vals[] = {"1", "EXHAUSTIVE"};
    Ort::ThrowOnError(api->UpdateCUDAProviderOptions(cuda, keys, vals, 2));
    Ort::ThrowOnError(api->UpdateCUDAProviderOptionsWithValue(cuda, "user_compute_stream", stream));
    so.AppendExecutionProvider_CUDA_V2(*cuda);
    api->ReleaseCUDAProviderOptions(cuda);
    session_.reset(new Ort::Session(*env_, path.c_str(), so));

    Ort::AllocatorWithDefaultOptions alloc;
    in_name_ = session_->GetInputNameAllocated(0, alloc).get();
    out_name_ = session_->GetOutputNameAllocated(0, alloc).get();
    auto in_shape = session_->GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
    auto out_shape = session_->GetOutputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
    if (in_shape.size() != 4 || out_shape.size() != 3 || in_shape[2] <= 0 || out_shape[1] <= 0)
      throw std::runtime_error("expected static input 1x3xHxW and output 1xNxC: " + path);
    in_h_ = int(in_shape[2]);
    in_w_ = int(in_shape[3]);
    num_anchors_ = int(out_shape[1]);
    stride_ = int(out_shape[2]);

    size_t in_n = size_t(3) * in_w_ * in_h_, out_n = size_t(num_anchors_) * stride_;
    CK(cudaMalloc(reinterpret_cast<void**>(&d_in_), in_n * sizeof(float)));
    CK(cudaMalloc(reinterpret_cast<void**>(&d_out_), out_n * sizeof(float)));

    Ort::MemoryInfo mem("Cuda", OrtDeviceAllocator, 0, OrtMemTypeDefault);
    int64_t ishape[4] = {1, 3, in_h_, in_w_};
    int64_t oshape[3] = {1, num_anchors_, stride_};
    in_val_ = Ort::Value::CreateTensor<float>(mem, d_in_, in_n, ishape, 4);
    out_val_ = Ort::Value::CreateTensor<float>(mem, d_out_, out_n, oshape, 3);
    binding_.reset(new Ort::IoBinding(*session_));
    binding_->BindInput(in_name_.c_str(), in_val_);
    binding_->BindOutput(out_name_.c_str(), out_val_);
    run_opts_.reset(new Ort::RunOptions);
  }

  ~OrtBackend() override {
    binding_.reset();
    cudaFree(d_in_);
    cudaFree(d_out_);
  }

  const char* Name() const override { return "onnxruntime-cuda"; }

  void Enqueue() override { session_->Run(*run_opts_, *binding_); }

 private:
  std::unique_ptr<Ort::Env> env_;
  std::unique_ptr<Ort::Session> session_;
  std::unique_ptr<Ort::IoBinding> binding_;
  // Ort objects are created only after InitApi(): a plain member would be
  // constructed before the constructor body and crash on the null API table.
  std::unique_ptr<Ort::RunOptions> run_opts_;
  Ort::Value in_val_{nullptr}, out_val_{nullptr};
  std::string in_name_, out_name_;
};

}  // namespace

std::unique_ptr<InferBackend> MakeOrtBackend(const std::string& path, cudaStream_t stream) {
  return std::unique_ptr<InferBackend>(new OrtBackend(path, stream));
}
