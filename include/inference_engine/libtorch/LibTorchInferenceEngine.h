// inference_engine/libtorch/LibTorchInferenceEngine.h
#pragma once

#include <memory>
#include "utility/logger.h"
#include "utility/tools.h"
#include "inference_engine/BasePolicyInferenceEngine.h"
#include <torch/torch.h>
#include <torch/script.h>

class LibTorchInferenceEngine : public BasePolicyInferenceEngine {
public:
    LibTorchInferenceEngine(std::shared_ptr<const BaseRobotConfig> cfg,
                            std::shared_ptr<const BaseTaskCfg> task_cfg, 
                            const std::string& device,
                            const std::string& precision);
    void loadModel();
    void warmUp(int rounds = 10) override;
    Eigen::VectorXf predict(const Eigen::VectorXf& observation) override;

private:
    torch::Device device_;
    torch::Dtype precision_ = torch::kFloat32; // default precision
    torch::jit::Module module_;
    torch::Tensor obTorch, acTorch;
    std::vector<c10::IValue> obVector{}; 
};
