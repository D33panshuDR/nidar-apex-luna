// TensorRT backend: the deployment path on the Jetson. Loads an engine built
// ON the device (edge/build_trt_engine.sh) and enqueues it asynchronously on
// the pipeline stream. Supports the binding API of TensorRT 8.x (Jetson Nano,
// JetPack 4.6 = TRT 8.2) and the named-tensor API of TensorRT 10 (Orin,
// JetPack 6), which removed bindings.
#include <NvInfer.h>

#include <fstream>
#include <iostream>
#include <stdexcept>
#include <vector>

#include "backend.h"

namespace {

#define CK(expr)                                                                       \
  do {                                                                                 \
    cudaError_t e_ = (expr);                                                           \
    if (e_ != cudaSuccess) throw std::runtime_error(std::string(#expr) + ": " + cudaGetErrorString(e_)); \
  } while (0)

class Logger : public nvinfer1::ILogger {
  void log(Severity s, const char* msg) noexcept override {
    if (s <= Severity::kWARNING) std::cerr << "[TRT] " << msg << "\n";
  }
};

class TrtBackend : public InferBackend {
 public:
  TrtBackend(const std::string& path, cudaStream_t stream) : stream_(stream) {
    std::ifstream f(path, std::ios::binary | std::ios::ate);
    if (!f) throw std::runtime_error("cannot open engine: " + path);
    std::vector<char> blob(size_t(f.tellg()));
    f.seekg(0);
    f.read(blob.data(), blob.size());

    static Logger logger;
    runtime_.reset(nvinfer1::createInferRuntime(logger));
#if NV_TENSORRT_MAJOR >= 8
    engine_.reset(runtime_->deserializeCudaEngine(blob.data(), blob.size()));
#else
    engine_.reset(runtime_->deserializeCudaEngine(blob.data(), blob.size(), nullptr));
#endif
    if (!engine_) throw std::runtime_error("cannot deserialize engine: " + path);
    ctx_.reset(engine_->createExecutionContext());

    nvinfer1::Dims in_d{}, out_d{};
#if NV_TENSORRT_MAJOR >= 10
    for (int i = 0; i < engine_->getNbIOTensors(); ++i) {
      const char* n = engine_->getIOTensorName(i);
      if (engine_->getTensorIOMode(n) == nvinfer1::TensorIOMode::kINPUT) {
        in_name_ = n;
        in_d = engine_->getTensorShape(n);
      } else {
        out_name_ = n;
        out_d = engine_->getTensorShape(n);
      }
    }
#else
    if (engine_->getNbBindings() != 2) throw std::runtime_error("engine must have 1 input + 1 output");
    for (int i = 0; i < 2; ++i) {
      if (engine_->bindingIsInput(i)) {
        in_idx_ = i;
        in_d = engine_->getBindingDimensions(i);
      } else {
        out_idx_ = i;
        out_d = engine_->getBindingDimensions(i);
      }
    }
#endif
    if (in_d.nbDims != 4 || out_d.nbDims != 3) throw std::runtime_error("expected 1x3xHxW -> 1xNxC");
    in_h_ = in_d.d[2];
    in_w_ = in_d.d[3];
    num_anchors_ = out_d.d[1];
    stride_ = out_d.d[2];
    CK(cudaMalloc(reinterpret_cast<void**>(&d_in_), size_t(3) * in_w_ * in_h_ * sizeof(float)));
    CK(cudaMalloc(reinterpret_cast<void**>(&d_out_), size_t(num_anchors_) * stride_ * sizeof(float)));
#if NV_TENSORRT_MAJOR >= 10
    ctx_->setTensorAddress(in_name_.c_str(), d_in_);
    ctx_->setTensorAddress(out_name_.c_str(), d_out_);
#else
    bindings_[in_idx_] = d_in_;
    bindings_[out_idx_] = d_out_;
#endif
  }

  ~TrtBackend() override {
    ctx_.reset();
    engine_.reset();
    runtime_.reset();
    cudaFree(d_in_);
    cudaFree(d_out_);
  }

  const char* Name() const override { return "tensorrt"; }

  void Enqueue() override {
#if NV_TENSORRT_MAJOR >= 10
    bool ok = ctx_->enqueueV3(stream_);
#else
    bool ok = ctx_->enqueueV2(bindings_, stream_, nullptr);
#endif
    if (!ok) throw std::runtime_error("TensorRT enqueue failed");
  }

 private:
  // TRT 8 objects are deleted with destroy() before 8.0; delete works from 8.0 on.
  struct Del {
    template <typename T>
    void operator()(T* p) const {
#if NV_TENSORRT_MAJOR >= 8
      delete p;
#else
      p->destroy();
#endif
    }
  };
  cudaStream_t stream_;
  std::unique_ptr<nvinfer1::IRuntime, Del> runtime_;
  std::unique_ptr<nvinfer1::ICudaEngine, Del> engine_;
  std::unique_ptr<nvinfer1::IExecutionContext, Del> ctx_;
#if NV_TENSORRT_MAJOR >= 10
  std::string in_name_, out_name_;
#else
  int in_idx_ = 0, out_idx_ = 1;
  void* bindings_[2] = {nullptr, nullptr};
#endif
};

}  // namespace

std::unique_ptr<InferBackend> MakeTrtBackend(const std::string& path, cudaStream_t stream) {
  return std::unique_ptr<InferBackend>(new TrtBackend(path, stream));
}
