// inference_engine/tensorrt/TensorRT10InferenceEngine.h
#pragma once

#include <NvInfer.h>
#include <cuda_runtime_api.h>
#include <fstream>
#include <vector>
#include <cassert>
#include <numeric>
#include <chrono>
#include <cmath>
#include <algorithm>
#include <memory>
#include <string>
#include <cuda_fp16.h>
#include "inference_engine/BasePolicyInferenceEngine.h"
#include "utility/logger.h"

using namespace nvinfer1;

// ---------- Smart Destroy Helper ----------
template <typename T>
struct TRTDestroyer {
    void operator()(T* obj) const {
        delete obj;   // TRT10用delete释放对象
    }
};

// ---------- Logger ----------
class Logger : public ILogger {
public:
    void log(Severity severity, const char* msg) noexcept override {
        if (severity <= Severity::kWARNING)
            FRC_INFO("[TensorRT10InferenceEngine.log] " << msg);
    }
};

class TensorRT10InferenceEngine : public BasePolicyInferenceEngine {
public:
    explicit TensorRT10InferenceEngine(std::shared_ptr<const BaseRobotConfig> cfg,
                                     std::shared_ptr<const BaseTaskCfg> task_cfg,
                                     const std::string& device,
                                     const std::string& precision);
    void loadModel();
    void warmUp(int rounds = 10) override;
    Eigen::VectorXf predict(const Eigen::VectorXf& observation) override;

private:
    Logger logger_;
    cudaStream_t stream_{nullptr};

    std::unique_ptr<IRuntime, TRTDestroyer<IRuntime>> runtime_;
    std::unique_ptr<ICudaEngine, TRTDestroyer<ICudaEngine>> engine_;
    std::unique_ptr<IExecutionContext, TRTDestroyer<IExecutionContext>> context_;

    DataType input_dtype_;
    DataType output_dtype_;

    void* buffers_[2]{nullptr, nullptr};
    size_t inputSize_{0};
    size_t outputSize_{0};

    std::string inputName_;
    std::string outputName_;

    int volume(const Dims& dims) const {
        return std::accumulate(dims.d, dims.d + dims.nbDims, 1, std::multiplies<int>());
    }

    std::vector<char> loadEngineFile(const std::string& path)
    {
        std::ifstream file(path, std::ios::binary);
        if (!file) throw std::runtime_error("Failed to open engine file: " + path);
        return std::vector<char>(std::istreambuf_iterator<char>(file), {});
    }
};
