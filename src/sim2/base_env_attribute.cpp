// ===== src/sim2/base_env_attribute.cpp =====
#include "sim2/base_env_attribute.h"

BaseEnvAttribute::BaseEnvAttribute(std::shared_ptr<const BaseRobotConfig> cfg)
    : cfg_(cfg),
      hands_type_(cfg->hands_type),
      robotName_(cfg->robot_name),
      jointDim_(cfg->num_actions),
      handsDim_(cfg->getHandsConfig(cfg->hands_type).hands_num),
      control_dt_(cfg->getPolicyDt()),
      simulation_dt_(cfg->simulation_dt)
{
  loadHandsConfig();
}

void BaseEnvAttribute::initAttribute(){
  computeModelDimensions();

  // init state
  setZeroState();
  setPDGain();
  printConfingInfo();
}

void BaseEnvAttribute::computeModelDimensions(){
  actuatorDim_ = jointDim_ + handsDim_; 
  gcDim_ = actuatorDim_ + 7;
  gvDim_ = actuatorDim_ + 6;
}

void BaseEnvAttribute::loadHandsConfig(){
  hand_cfg = cfg_->getHandsConfig(cfg_->hands_type);

  left_hand_num_dof_   = hand_cfg.left_hand_num_dof;
  right_hand_num_dof_  = hand_cfg.right_hand_num_dof;
  joint_concat_index_  = hand_cfg.joint_concat_index;
  joint_split_index_   = hand_cfg.joint_split_index;
}

void BaseEnvAttribute::printConfingInfo(){
  FRC_INFO("[BaseEnvAttribute.printConfingInfo] Robot name: " << robotName_);
  DBG_INFO("[BaseEnvAttribute.printConfingInfo] GC (qpos) Dim: " << gcDim_);
  DBG_INFO("[BaseEnvAttribute.printConfingInfo] GV (qvel) Dim: " << gvDim_);
  DBG_INFO("[BaseEnvAttribute.printConfingInfo] Actuator Dim: " << actuatorDim_);
  DBG_INFO("[BaseEnvAttribute.printConfingInfo] Joint Dim: " << jointDim_ << ", Hands Dim: " << handsDim_);
  DBG_INFO("[BaseEnvAttribute.printConfingInfo] Hands type: " << hands_type_);
}

void BaseEnvAttribute::setZeroState(){
  gc_.setZero(gcDim_); gv_.setZero(gvDim_);    
  pTarget.setZero(actuatorDim_); vTarget.setZero(actuatorDim_); 
  fullPGain.setZero(actuatorDim_); fullDGain.setZero(actuatorDim_);
  jointPTarget.setZero(jointDim_); jointVTarget.setZero(jointDim_);
  jointPGain.setZero(jointDim_); jointDGain.setZero(jointDim_); 
  handsPTarget.setZero(handsDim_); handsVTarget.setZero(handsDim_);
  handsPGain.setZero(handsDim_); handsDGain.setZero(handsDim_);
  leftHandPGain.setZero(left_hand_num_dof_); leftHandDGain.setZero(left_hand_num_dof_);
  rightHandPGain.setZero(right_hand_num_dof_); rightHandDGain.setZero(right_hand_num_dof_);
  tauCmd.setZero(actuatorDim_); 
}

void BaseEnvAttribute::setPDGain(){
  // PGain
  jointPGain      = cfg_->kP;
  leftHandPGain   = hand_cfg.kp_left;
  rightHandPGain  = hand_cfg.kp_right;
  handsPGain << leftHandPGain, rightHandPGain;
  Eigen::VectorXf raw_kp(actuatorDim_);
  raw_kp << jointPGain, leftHandPGain, rightHandPGain;
  fullPGain = tools::resolveCompatibilityConcat(raw_kp, joint_concat_index_);
  
  // DGain
  jointDGain      = cfg_->kD;
  leftHandDGain   = hand_cfg.kd_left;
  rightHandDGain  = hand_cfg.kd_right;
  handsDGain << leftHandDGain, rightHandDGain;
  Eigen::VectorXf raw_kd(actuatorDim_);
  raw_kd << jointDGain, leftHandDGain, rightHandDGain;
  fullDGain = tools::resolveCompatibilityConcat(raw_kd, joint_concat_index_);
}