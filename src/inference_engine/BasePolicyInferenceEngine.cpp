#include "inference_engine/BasePolicyInferenceEngine.h"
#include "utility/logger.h"
#include "tasks/BaseTask.h" 

BasePolicyInferenceEngine::BasePolicyInferenceEngine(std::shared_ptr<const BaseRobotConfig> cfg, 
                                                     std::shared_ptr<const BaseTaskCfg> task_cfg, 
                                                     const std::string& device, 
                                                     const std::string& precision)
 :cfg_(cfg),
  task_cfg_(task_cfg),
  obDim(task_cfg->getNumObs()),
  acDim(task_cfg->getNumActions()),
  hiddenDim(task_cfg->getNumHidden()),
  outputAdditionalDim(task_cfg->getNumOutputAdditional()),
  policy_path_(task_cfg->getPolicyPath()),
  openvino_path_(task_cfg->getOpenVINOPath()),
  engine_path_(task_cfg->getEnginePath()),
  precision_str_(precision)
{
  if (hiddenDim <= 0) return;
  if (hiddenDim > 0) {
    prev_hidden_state_ = Eigen::VectorXf::Zero(hiddenDim);
    DBG_INFO("[BasePolicyInferenceEngine.Const] Hidden state initialized");
  }
}

void BasePolicyInferenceEngine::reset(bool mocap_quat_init){
  if (hiddenDim <= 0) return;
  prev_hidden_state_.setZero();
  if (mocap_quat_init){
    prev_hidden_state_(7*0 + 3) = 1; // 初始化四元数 w=1
    prev_hidden_state_(7*1 + 3) = 1;
    prev_hidden_state_(7*2 + 3) = 1; 
    DBG_INFO("[BasePolicyInferenceEngine.reset] Hidden state reset with fournion w=1");
  } else {
    DBG_INFO("[BasePolicyInferenceEngine.reset] Hidden state reset");
  }
}
