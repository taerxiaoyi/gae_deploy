#include "inference_engine/openvino/OpenVINOInferenceEngine.h"

OpenVINOInferenceEngine::OpenVINOInferenceEngine(
    std::shared_ptr<const BaseRobotConfig> cfg,
    std::shared_ptr<const BaseTaskCfg> task_cfg,
    const std::string& device,
    const std::string& precision)
    : BasePolicyInferenceEngine(cfg, task_cfg, device, precision),
      device_(device)
{
    // OpenVINO device must be uppercase
    std::transform(device_.begin(), device_.end(), device_.begin(), ::toupper);
    loadModel();
}

void OpenVINOInferenceEngine::loadModel() {
    try {
        FRC_INFO("[OpenVINOInferenceEngine.loadModel] predefine:loading_model");
        // check xml file if exists
        if (!std::filesystem::exists(openvino_path_)) {
            FRC_ERROR("[OpenVINOInferenceEngine.loadModel] xml file not found: " << openvino_path_);
            std::exit(EXIT_FAILURE);
        }

        // check bin file if exists
        std::string bin_path = openvino_path_;
        size_t pos = bin_path.rfind(".xml");
        if (pos != std::string::npos) bin_path.replace(pos, 4, ".bin");
        if (!std::filesystem::exists(bin_path)) {
            FRC_ERROR("[OpenVINOInferenceEngine.loadModel] bin file not found: " << bin_path);
            std::exit(EXIT_FAILURE);
        }

        DBG_INFO("[OpenVINOInferenceEngine] XML: " << openvino_path_);
        DBG_INFO("[OpenVINOInferenceEngine] BIN: " << bin_path);

        auto model      = core_.read_model(openvino_path_);
        compiled_model_ = core_.compile_model(model, device_, ov::hint::performance_mode(device_ == "NPU" ? ov::hint::PerformanceMode::THROUGHPUT : ov::hint::PerformanceMode::LATENCY));
        infer_request_  = compiled_model_.create_infer_request();
        input_tensor_   = infer_request_.get_input_tensor();
        output_tensor_  = infer_request_.get_output_tensor();
        DBG_INFO("[OpenVINOInferenceEngine.loadModel] model loaded: " << openvino_path_);
        FRC_INFO("[OpenVINOInferenceEngine.loadModel] predefine:model_loading_complete");
    } catch (const std::exception& e) {
        FRC_ERROR("[OpenVINOInferenceEngine.loadModel] predefine:failed_load_model" << e.what());
        std::exit(EXIT_FAILURE);
    }
}

void OpenVINOInferenceEngine::warmUp(int rounds) {
    int input_dim = obDim + hiddenDim;
    DBG_INFO("[OpenVINOInferenceEngine.WarmUp] Running " << rounds
             << " rounds using random inputs... (input_dim=" << input_dim
             << ", ob_dim=" << obDim
             << ", hidden_dim=" << hiddenDim << ")");

    for (int i = 0; i < rounds; i++) {
        Eigen::VectorXf dummy_input = Eigen::VectorXf::Ones(input_dim)
                                    + Eigen::VectorXf::Random(input_dim) * 0.91f;
        std::memcpy(input_tensor_.data<float>(),
                    dummy_input.data(),
                    sizeof(float) * input_dim);
        infer_request_.infer();
        if (i < 3) {
            float v = output_tensor_.data<float>()[1];
            DBG_INFO("[OpenVINOInferenceEngine.warmUp] Warm up " << i << "th Action: " << v);
        }
    }
}

Eigen::VectorXf OpenVINOInferenceEngine::predict(const Eigen::VectorXf& observation) {
    int input_dim = obDim + hiddenDim;
    Eigen::VectorXf input(input_dim);
    input.head(obDim) = observation;
    if (hiddenDim > 0)
        input.tail(hiddenDim) = prev_hidden_state_;

    std::memcpy(input_tensor_.data<float>(),
                input.data(),
                sizeof(float) * input_dim);

    infer_request_.infer();

    float* out_ptr = output_tensor_.data<float>();

    int total_dim = acDim + outputAdditionalDim + hiddenDim;

    Eigen::VectorXf output =
        Eigen::Map<Eigen::VectorXf>(out_ptr, total_dim);

    Eigen::VectorXf actionWithAdditionalState =
        output.head(acDim + outputAdditionalDim);

    if (hiddenDim > 0)
        prev_hidden_state_ = output.tail(hiddenDim);

    return actionWithAdditionalState;
}
