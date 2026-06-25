// inference_engine/tensorrt/TensorRT10InferenceEngine.cpp
#include "inference_engine/tensorrt/TensorRT10InferenceEngine.h"

inline size_t getElementSize(nvinfer1::DataType dtype) {
    switch (dtype) {
        case nvinfer1::DataType::kFLOAT: return 4;
        case nvinfer1::DataType::kHALF:  return 2;
        case nvinfer1::DataType::kINT8:  return 1;
        case nvinfer1::DataType::kINT32: return 4;
        default: throw std::runtime_error("Unsupported DataType");
    }
}

static void dumpFloatBin(const std::string& path, const float* data, size_t count)
{
    std::ofstream ofs(path, std::ios::binary);
    if (!ofs) {
        throw std::runtime_error("Failed to open dump file: " + path);
    }

    ofs.write(reinterpret_cast<const char*>(data), count * sizeof(float));

    if (!ofs) {
        throw std::runtime_error("Failed to write dump file: " + path);
    }
}

TensorRT10InferenceEngine::TensorRT10InferenceEngine(std::shared_ptr<const BaseRobotConfig> cfg,
                                                 std::shared_ptr<const BaseTaskCfg> task_cfg,
                                                 const std::string& device,
                                                 const std::string& precision)
    : BasePolicyInferenceEngine(cfg, task_cfg, device, precision)
{
    loadModel();
}

void TensorRT10InferenceEngine::loadModel() {
    FRC_INFO("[TensorRT10InferenceEngine.loadModel] predefine:loading_model");
    std::vector<char> engineData = loadEngineFile(engine_path_);
    DBG_INFO("[TensorRT10InferenceEngine.loadModel] Load engine file: " << engine_path_);
    FRC_INFO("[TensorRT10InferenceEngine.loadModel] predefine:model_loading_complete");

    runtime_ = std::unique_ptr<IRuntime, TRTDestroyer<IRuntime>>(createInferRuntime(logger_));
    engine_  = std::unique_ptr<ICudaEngine, TRTDestroyer<ICudaEngine>>(runtime_->deserializeCudaEngine(engineData.data(), engineData.size()));
    context_ = std::unique_ptr<IExecutionContext, TRTDestroyer<IExecutionContext>>(engine_->createExecutionContext());

    cudaStreamCreate(&stream_);

    // === 1. 遍历 IO tensor ===
    int nbTensors = engine_->getNbIOTensors();
    for (int i = 0; i < nbTensors; ++i) {
        const char* name = engine_->getIOTensorName(i);
        TensorIOMode mode = engine_->getTensorIOMode(name);

        if (mode == TensorIOMode::kINPUT) {
            inputName_ = name;
            DBG_INFO("[TensorRT10InferenceEngine.loadModel] Input:  " << name << " (index " << i << ")");
        } else {
            outputName_ = name;
            DBG_INFO("[TensorRT10InferenceEngine.loadModel] Output: " << name << " (index " << i << ")");
        }
    }

    // === 2. 获取 dtype ===
    input_dtype_  = engine_->getTensorDataType(inputName_.c_str());
    output_dtype_ = engine_->getTensorDataType(outputName_.c_str());

    DBG_INFO("[TensorRT10InferenceEngine.loadModel] Input dtype: " << static_cast<int>(input_dtype_));
    DBG_INFO("[TensorRT10InferenceEngine.loadModel] Output dtype: " << static_cast<int>(output_dtype_));

    // === 3. 获取维度 ===
    Dims inputDims  = engine_->getTensorShape(inputName_.c_str());
    Dims outputDims = engine_->getTensorShape(outputName_.c_str());

    inputSize_  = volume(inputDims)  * getElementSize(input_dtype_);
    outputSize_ = volume(outputDims) * getElementSize(output_dtype_);

    DBG_INFO("[TensorRT10InferenceEngine.loadModel] Input Size: " << inputSize_ / getElementSize(input_dtype_) << " floats");
    DBG_INFO("[TensorRT10InferenceEngine.loadModel] Hidden state Size: " << inputSize_ / getElementSize(input_dtype_) - obDim << " floats");
    DBG_INFO("[TensorRT10InferenceEngine.loadModel] Output Size: " << outputSize_ / getElementSize(output_dtype_) << " floats");

    // === 4. 分配显存 ===
    cudaMalloc(&buffers_[0], inputSize_);
    cudaMalloc(&buffers_[1], outputSize_);

    // === 5. 绑定输入输出 buffer ===
    context_->setTensorAddress(inputName_.c_str(),  buffers_[0]);
    context_->setTensorAddress(outputName_.c_str(), buffers_[1]);
}

void TensorRT10InferenceEngine::warmUp(int rounds) {
    DBG_INFO("[TensorRT10InferenceEngine.WarmUp] Running " << rounds << " rounds...");
    auto tmpContext = std::unique_ptr<IExecutionContext, TRTDestroyer<IExecutionContext>>(engine_->createExecutionContext());

    tmpContext->setTensorAddress(inputName_.c_str(),  buffers_[0]);
    tmpContext->setTensorAddress(outputName_.c_str(), buffers_[1]);

    // === 构造 dummy 输入 ===
    if (input_dtype_ == DataType::kFLOAT) {
        std::vector<float> dummy(inputSize_ / sizeof(float), 0.01f);
        cudaMemcpy(buffers_[0], dummy.data(), inputSize_, cudaMemcpyHostToDevice);
    } else if (input_dtype_ == DataType::kHALF) {
        std::vector<__half> dummy(inputSize_ / sizeof(__half));
        for (auto& val : dummy) val = __float2half(0.01f);
        cudaMemcpy(buffers_[0], dummy.data(), dummy.size() * sizeof(__half), cudaMemcpyHostToDevice);
    }

    for (int i = 0; i < rounds; ++i) {
        tmpContext->enqueueV3(stream_);
        cudaStreamSynchronize(stream_);
    }
}

Eigen::VectorXf TensorRT10InferenceEngine::predict(const Eigen::VectorXf& observation) {
    Eigen::VectorXf input(obDim + hiddenDim);
    input.head(obDim) = observation;
    if (hiddenDim > 0) input.tail(hiddenDim) = prev_hidden_state_;

    // === 检查输入 dtype ===
    if (input_dtype_ != nvinfer1::DataType::kFLOAT) {
        throw std::runtime_error("Only FLOAT input dump is supported for obs.bin");
    }

    // === 检查 Eigen input size 是否和 TensorRT engine 输入一致 ===
    const size_t expectedInputBytes = static_cast<size_t>(input.size()) * sizeof(float);
    if (expectedInputBytes != inputSize_) {
        throw std::runtime_error(
            "Input size mismatch: Eigen input bytes = " + std::to_string(expectedInputBytes) +
            ", TensorRT input bytes = " + std::to_string(inputSize_)
        );
    }

    // === 第 1000 次 predict 时 dump obs.bin ===
    static std::atomic<uint64_t> predictCounter{0};
    const uint64_t currentPredictCount =
        predictCounter.fetch_add(1, std::memory_order_relaxed) + 1;

    if (currentPredictCount == 1000) {
        const char* envPath = std::getenv("TRT_DUMP_OBS_PATH");
        std::cout << "000000" << std::endl;
        std::string dumpPath = envPath ? std::string(envPath) : std::string("obs.bin");

        dumpFloatBin(dumpPath, input.data(), static_cast<size_t>(input.size()));

        DBG_INFO("[TensorRT10InferenceEngine.predict] Dumped obs at predict count "
                 << currentPredictCount
                 << " to " << dumpPath
                 << ", float count = " << input.size()
                 << ", bytes = " << expectedInputBytes);
    }

    cudaMemcpy(buffers_[0], input.data(), inputSize_, cudaMemcpyHostToDevice);

    context_->enqueueV3(stream_);
    cudaStreamSynchronize(stream_);

    const int total_output_len = outputSize_ / getElementSize(output_dtype_);
    std::vector<float> output_data(total_output_len);
    cudaMemcpy(output_data.data(), buffers_[1], outputSize_, cudaMemcpyDeviceToHost);
    
    if (currentPredictCount == 1000) {
        const char* outEnvPath = std::getenv("TRT_DUMP_OUTPUT_PATH");
        std::string outDumpPath = outEnvPath ? std::string(outEnvPath) : std::string("output.bin");

        dumpFloatBin(outDumpPath, output_data.data(), static_cast<size_t>(output_data.size()));

        DBG_INFO("[TensorRT10InferenceEngine.predict] Dumped output at predict count "
                << currentPredictCount
                << " to " << outDumpPath
                << ", float count = " << output_data.size()
                << ", bytes = " << output_data.size() * sizeof(float));
    }

    Eigen::VectorXf output = Eigen::Map<Eigen::VectorXf>(output_data.data(), total_output_len);
    Eigen::VectorXf actionWithAdditonalState = output.head(acDim + outputAdditionalDim);

    if (hiddenDim > 0)
        prev_hidden_state_ = output.tail(hiddenDim);

    return actionWithAdditonalState;
}

int TensorRT10InferenceEngine::volume(const Dims& dims) const {
    return std::accumulate(dims.d, dims.d + dims.nbDims, 1, std::multiplies<int>());
}

std::vector<char> TensorRT10InferenceEngine::loadEngineFile(const std::string& path)
{
    std::ifstream file(path, std::ios::binary);
    if (!file) throw std::runtime_error("Failed to open engine file: " + path);

    file.seekg(0, std::ios::end);
    size_t size = file.tellg();
    file.seekg(0, std::ios::beg);

    std::vector<char> engineData(size);
    file.read(engineData.data(), size);
    return engineData;
}
