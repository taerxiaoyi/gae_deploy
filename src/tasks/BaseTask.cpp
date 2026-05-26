// tasks/BaseTask.cpp
#include "tasks/BaseTask.h"

BaseTask::BaseTask(std::shared_ptr<const BaseRobotConfig> cfg,
                   std::shared_ptr<const BaseTaskCfg> task_cfg, 
                   const std::string& device,
                   const std::string& inference_engine_type,
                   const std::string& precision, 
                   bool mocap_quat_init)
    : cfg_(cfg), 
      handsDim(cfg->getHandsConfig(cfg->hands_type).hands_num),
      task_cfg_(task_cfg),
      obDim(task_cfg->getNumObs()),
      acDim(task_cfg->getNumActions()), 
      outputAdditionalDim(task_cfg->getNumOutputAdditional()),
      mocap_quat_init_(mocap_quat_init)
{
  action.setZero(acDim);
  actionPrev.setZero(acDim);
  observation.setZero(obDim);

  try {
    engine_ = PolicyInferenceEngineFactory::create(inference_engine_type,
                                                   cfg,
                                                   task_cfg,
                                                   device,
                                                   precision);
    engine_->warmUp(3);
    engine_->reset(mocap_quat_init_);
    DBG_INFO("[BaseTask.Const] Policy Inference Engine created with {" << inference_engine_type << "} backend " << "and {" << precision << "} precision!");
  } catch (const std::exception &e) {
    FRC_ERROR("[BaseTask.Const] predefine:failed_create_inference_engine" << e.what());
    std::exit(EXIT_FAILURE);
  }
}

void BaseTask::resolveSelfObservation(const CustomTypes::RobotData &raw_obs) {
  Eigen::Vector3f projected_gravity_b   = tools::quat_rotate_inverse_on_gravity(raw_obs.root_rot) * task_cfg_->self_obs_scale.at("projected_gravity_b");
  Eigen::Vector3f root_ang_vel_b        = raw_obs.root_ang_vel * task_cfg_->self_obs_scale.at("root_ang_vel_b");
  Eigen::VectorXf joint_pos             = (raw_obs.joint_pos - task_cfg_->default_angles) * task_cfg_->self_obs_scale.at("joint_pos");
  Eigen::VectorXf joint_vel             = raw_obs.joint_vel * task_cfg_->self_obs_scale.at("joint_vel");
  Eigen::VectorXf last_action_scaled    = actionPrev * task_cfg_->self_obs_scale.at("action");

  observation.segment(0, 3)                  = projected_gravity_b;
  observation.segment(3, 3)                  = root_ang_vel_b;
  observation.segment(6, acDim)              = joint_pos(cfg_->env2actor);
  observation.segment(6 + acDim, acDim)      = joint_vel(cfg_->env2actor);
  if (is_warm_up_) observation.segment(6 + 2 * acDim, acDim) = (raw_obs.joint_pos - task_cfg_->default_angles)(cfg_->env2actor) / task_cfg_->self_obs_scale.at("action");
  else observation.segment(6 + 2 * acDim, acDim) = last_action_scaled;
}

void BaseTask::resolveObservation(const CustomTypes::RobotData &raw_obs) {
  resolveSelfObservation(raw_obs);
  resolveTaskObservation(raw_obs);
}

CustomTypes::Action BaseTask::getAction(const CustomTypes::RobotData &robotData){
  // 1. parse observation
  resolveObservation(robotData);

  if (!observation.allFinite()) {
    FRC_ERROR("[BaseTask.getAction] Observation contains nan or inf! Abort.");
    std::exit(1);
  }

  // 2. get policy output
  auto output = engine_->predict(observation);
  action      = output.head(acDim);

  if (outputAdditionalDim > 0){
    auto additionalState = output.tail(outputAdditionalDim);
    processAdditionalState(additionalState);
  }
  
  // 3. clip action
  for (int i = 0; i < action.size(); ++i) {
    if (action[i] >  task_cfg_->action_clip_) action[i] = task_cfg_->action_clip_;
    if (action[i] < -task_cfg_->action_clip_) action[i] = -task_cfg_->action_clip_;
  }

  // 4. constrcut robot action
  CustomTypes::Action robotAction = CustomTypes::zeroAction(acDim, handsDim);
  robotAction.timestamp = robotData.timestamp;
  
  robotAction.motorPosition = action(cfg_->actor2env).cwiseProduct(task_cfg_->action_scale_) + task_cfg_->default_angles; 
  robotAction.motorVelocity.setZero();
  robotAction.motorTorque.setZero();
  robotAction.kP = task_cfg_->kP_;
  robotAction.kD = task_cfg_->kD_;

  robotAction.handsPosition.setZero();
  robotAction.handsVelocity.setZero();
  robotAction.handsTorque.setZero();
  robotAction.handskP = task_cfg_->hands_kP_;
  robotAction.handskD = task_cfg_->hands_kD_;

  // 5. save last action
  actionPrev = action;
  
  return robotAction;
}

CustomTypes::Action BaseTask::getActionWarmUp(const CustomTypes::RobotData &robotData){
    is_warm_up_ = true;
    CustomTypes::Action robotAction = getAction(robotData);
    is_warm_up_ = false;
    return robotAction;
}

void BaseTask::processAdditionalState(const Eigen::VectorXf& additionalState) {
  visualization_ = additionalState;
}

const Eigen::VectorXf& BaseTask::getVisualization() const{
  return visualization_;
}

void BaseTask::reset(bool mocap_quat_init){
  engine_->reset(mocap_quat_init);
}

MocapUE_Msg BaseTask::getMocapUEMsg() const{
  return last_mocap_msg;
}
