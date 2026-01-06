// tasks/BaseTask.cpp
#include "tasks/BaseTask.h"

BaseTask::BaseTask(std::shared_ptr<const BaseRobotConfig> cfg,
                   std::shared_ptr<const BaseTaskCfg> task_cfg, 
                   const std::string& device,
                   const std::string& hands_type,
                   const std::string& inference_engine_type,
                   const std::string& precision)
    : cfg_(cfg), 
      kP_(cfg->kP),
      kD_(cfg->kD),
      handsDim(cfg->hand_map.at(hands_type).hands_num),
      hands_type_(hands_type),
      task_cfg_(task_cfg),
      obDim(task_cfg->getNumObs()),
      acDim(task_cfg->getNumActions()), 
      outputAdditionalDim(task_cfg->getNumOutputAdditional()),
      counter_(0), 
      start_(false) 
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
    engine_->reset("reset_hist_buffer");
    DBG_INFO("[BaseTask.Const] Policy Inference Engine created with {" << inference_engine_type << "} backend " << "and {" << precision << "} precision!");
  } catch (const std::exception &e) {
      FRC_ERROR("[BaseTask.Const] predefine:failed_create_inference_engine" << e.what());
    std::exit(EXIT_FAILURE);
  }
}

void BaseTask::resolveSelfObservation(const CustomTypes::RobotData &raw_obs) {
  Eigen::Vector3f projected_gravity_b   = tools::quat_rotate_inverse_on_gravity(raw_obs.root_rot * cfg_->obs_scale_projected_gravity_b);
  Eigen::Vector3f root_ang_vel_b        = raw_obs.root_ang_vel * cfg_->ang_vel_scale;
  Eigen::VectorXf joint_pos             = (raw_obs.joint_pos - cfg_->default_angles) * cfg_->dof_pos_scale;
  Eigen::VectorXf joint_vel             = raw_obs.joint_vel * cfg_->dof_vel_scale;
  Eigen::VectorXf last_action_scaled    = actionPrev * cfg_->obs_scale_action;
  // Eigen::Vector3f cmd                = raw_obs.targetCMD.cwiseProduct(cfg_->cmd_scale);

  observation.segment(0, 3)                  = projected_gravity_b;
  observation.segment(3, 3)                  = root_ang_vel_b;
  observation.segment(6, acDim)              = joint_pos(cfg_->env2actor);
  observation.segment(6 + acDim, acDim)      = joint_vel(cfg_->env2actor);
  if (is_warm_up_ == 1) observation.segment(6 + 2 * acDim, acDim)  = (raw_obs.joint_pos - cfg_->default_angles)(cfg_->env2actor) / cfg_->obs_scale_action;
  else observation.segment(6 + 2 * acDim, acDim)  = last_action_scaled;
  // guoqing best config
  // else observation.segment(6 + 2 * acDim, acDim)  = actionPrev;
  // observation.segment(6 + 3 * acDim, 3)           = cmd;
}

void BaseTask::resolveObservation(const CustomTypes::RobotData &raw_obs) {
  resolveSelfObservation(raw_obs);
  resolveTaskObservation(raw_obs);
}

CustomTypes::Action BaseTask::getAction(const CustomTypes::RobotData &robotData){
  ++counter_;
  
  // 1. parse observation
  resolveObservation(robotData);

  if (!observation.allFinite()) {
      FRC_ERROR("[BaseTask.getAction] predefine:obs_contains_nan_or_inf");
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
    if (action[i] > task_cfg_->action_clip) action[i]  = task_cfg_->action_clip;
    if (action[i] < -task_cfg_->action_clip) action[i] = -task_cfg_->action_clip;
  }

  // 4. constrcut robot action
  CustomTypes::Action robotAction = CustomTypes::zeroAction(acDim, handsDim);
  robotAction.timestamp = robotData.timestamp;
  
  robotAction.motorPosition = action(cfg_->actor2env) * cfg_->action_scale + cfg_->default_angles; 
  robotAction.motorVelocity.setZero();
  robotAction.motorTorque.setZero();

  robotAction.handsPosition.setZero();
  robotAction.handsVelocity.setZero();
  robotAction.handsTorque.setZero();
  // robotAction.kP = kP_;
  // robotAction.kD = kD_;

  // 5. save last action
  actionPrev = action;
  
  return robotAction;
}

CustomTypes::Action BaseTask::getActionWarmUp(const CustomTypes::RobotData &robotData){
    is_warm_up_ = 1;
    CustomTypes::Action robotAction = getAction(robotData);
    is_warm_up_ = 0;
    // getHandsAction(robotAction);
    return robotAction;
}

void BaseTask::processAdditionalState(const Eigen::VectorXf& additionalState) {
  visualization_ = additionalState;
}

const Eigen::VectorXf& BaseTask::getVisualization() const{
  return visualization_;
}

void BaseTask::reset(){
  counter_ = 0;
  start_   = false;
  engine_->reset("reset_hist_buffer");
}