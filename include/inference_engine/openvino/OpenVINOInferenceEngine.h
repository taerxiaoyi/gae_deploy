#pragma once

#include <memory>
#include <openvino/openvino.hpp>
#include <Eigen/Dense>
#include <filesystem>
#include "utility/logger.h"
#include "utility/tools.h"
#include "inference_engine/BasePolicyInferenceEngine.h"

class OpenVINOInferenceEngine : public BasePolicyInferenceEngine {
public:
    OpenVINOInferenceEngine(std::shared_ptr<const BaseRobotConfig> cfg,
                            std::shared_ptr<const BaseTaskCfg> task_cfg,
                            const std::string& device,
                            const std::string& precision);

    void loadModel();
    void warmUp(int rounds = 10) override;
    Eigen::VectorXf predict(const Eigen::VectorXf& observation) override;

private:
    std::string device_;

    ov::Core core_;
    ov::CompiledModel compiled_model_;
    ov::InferRequest infer_request_;

    ov::Tensor input_tensor_;
    ov::Tensor output_tensor_;
};
