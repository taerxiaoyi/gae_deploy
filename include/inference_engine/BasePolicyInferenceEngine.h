// inference_engine/BasePolicyInferenceEngine.h
#pragma once

#include "config/BaseRobotConfig.h" 

struct BaseTaskCfg;

class BasePolicyInferenceEngine {
public:
    BasePolicyInferenceEngine(std::shared_ptr<const BaseRobotConfig> cfg, 
                              std::shared_ptr<const BaseTaskCfg> task_cfg, 
                              const std::string& device, 
                              const std::string& precision);

    virtual ~BasePolicyInferenceEngine() = default;
    virtual void warmUp(int rounds = 10) {};
    virtual void reset(bool mocap_quat_init = false);
    virtual Eigen::VectorXf predict(const Eigen::VectorXf& observation) = 0;
    
protected:
    int obDim, acDim;
    int hiddenDim = 0;
    int outputAdditionalDim = 0;

    Eigen::VectorXf prev_hidden_state_;
    
    std::shared_ptr<const BaseRobotConfig> cfg_; 
    std::shared_ptr<const BaseTaskCfg> task_cfg_;
    std::string policy_path_, openvino_path_, engine_path_, precision_str_;
};