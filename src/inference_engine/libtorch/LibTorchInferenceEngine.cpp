// inference_engine/libtorch/LibTorchInferenceEngine.cpp
#include "inference_engine/libtorch/LibTorchInferenceEngine.h"

LibTorchInferenceEngine::LibTorchInferenceEngine(std::shared_ptr<const BaseRobotConfig> cfg,
                                                 std::shared_ptr<const BaseTaskCfg> task_cfg, 
                                                 const std::string& device,
                                                 const std::string& precision)
    : BasePolicyInferenceEngine(cfg, task_cfg, device, precision),
    device_(tools::getDefaultDevice(device)),
    precision_(tools::parseDtype(precision))
{
    loadModel();
}

void LibTorchInferenceEngine::loadModel(){
    try {
        FRC_INFO("[LibTorchInferenceEngine.loadModel] predefine:loading_model");
        module_ = torch::jit::load(policy_path_);
        module_.to(device_);
        module_.eval();
        DBG_INFO("[LibTorchInferenceEngine.loadModel] model loaded: " << policy_path_);
        FRC_INFO("[LibTorchInferenceEngine.loadModel] predefine:model_loading_complete");
    } catch (const std::exception& e) {
        FRC_ERROR("[LibTorchInferenceEngine.loadModel] [0x600010] Failed to load model: " << e.what());
        std::exit(EXIT_FAILURE);
    }
}

void LibTorchInferenceEngine::warmUp(int rounds) {
    int input_dim = obDim + hiddenDim;
    DBG_INFO("[LibTorchInferenceEngine.WarmUp] Running " << rounds 
             << " rounds using random inputs... (input_dim=" << input_dim << ", ob_dim=" << obDim << ", hidden_dim=" << hiddenDim << ")");

    for (int i = 0; i < rounds; i++) {
        // 构造随机输入：[obs | hidden_state]
        Eigen::VectorXf dummy_input = Eigen::VectorXf::Ones(input_dim) 
                                    + Eigen::VectorXf::Random(input_dim) * 0.91f;

        // 转为 tensor
        obTorch = torch::from_blob(dummy_input.data(), {1, input_dim})
                      .clone().to(device_, precision_);

        obVector.clear();
        obVector.emplace_back(obTorch);

        // 推理
        acTorch = module_.forward(obVector).toTensor().to(torch::kCPU, torch::kFloat32);

        if (i < 3) {
            DBG_INFO("[LibTorchInferenceEngine.warmUp] Warm up " << i 
                     << "th Action(" << acTorch.sizes() << "): " 
                     << *(acTorch.data_ptr<float>() + 1));
        }
    }
}

Eigen::VectorXf LibTorchInferenceEngine::predict(const Eigen::VectorXf& observation) {
    Eigen::VectorXf input(obDim + hiddenDim);    // 拼接输入
    input.head(obDim) = observation;

    if (hiddenDim > 0)
        input.tail(hiddenDim) = prev_hidden_state_;

    // 转换为 tensor
    obTorch = torch::from_blob(input.data(), {1, obDim + hiddenDim})
              .clone().to(device_, precision_);
              
    obVector.clear();
    obVector.emplace_back(obTorch);
    
    acTorch = module_.forward(obVector).toTensor().to(torch::kCPU, torch::kFloat32); // 推理完可转回 CPU
    
    // 安全方案：显式克隆，避免悬挂引用
    torch::Tensor output_tensor = acTorch.clone();  
    Eigen::VectorXf output = Eigen::Map<Eigen::VectorXf>(output_tensor.data_ptr<float>(), output_tensor.size(1));
    Eigen::VectorXf actionWithAdditonalState = output.head(acDim + outputAdditionalDim);
    
    if (hiddenDim > 0)
        prev_hidden_state_ = output.tail(hiddenDim);
        
    // DBG_INFO("[LibTorchInferenceEngine.predict] output_tensor shape: " << output_tensor.sizes());
    // DBG_INFO("[LibTorchInferenceEngine.predict] total_dim = " << output_tensor.size(1)
    //         << ", action_dim = " << acDim
    //         << ", hidden_dim = " << hiddenDim);

    return actionWithAdditonalState;
}

