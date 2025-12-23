// ===== src/sim2/base_env_attribute.cpp =====
#include "sim2/base_env_attribute.h"

BaseEnvAttribute::BaseEnvAttribute(std::shared_ptr<const BaseRobotConfig> cfg,
                                   const std::string& hands_type)
    : cfg_(cfg),
      hands_type_(hands_type),
      robotName_(cfg->robot_name),
      jointDim_(cfg->num_actions),
      handsDim_(cfg->hand_map.at(hands_type).hands_num),
      control_dt_(cfg->getPolicyDt()),
      simulation_dt_(cfg->simulation_dt)
{
    
}

void BaseEnvAttribute::computeModelDimensions(){
  actuatorDim_ = jointDim_ + handsDim_; 
  gcDim_ = actuatorDim_ + 7;
  gvDim_ = actuatorDim_ + 6;
}

void BaseEnvAttribute::loadHandsConfig(){
  const auto& hand_cfg = cfg_->hand_map.at(hands_type_);
  left_hand_num_dof_   = hand_cfg.left_hand_num_dof;
  right_hand_num_dof_  = hand_cfg.right_hand_num_dof;
  joint_concat_index_  = hand_cfg.joint_concat_index;
  joint_split_index_   = hand_cfg.joint_split_index;
}

void BaseEnvAttribute::printConfingInfo(){
  DBG_INFO("[BaseEnvAttribute.printConfingInfo] Robot name: " << robotName_);
  DBG_INFO("[BaseEnvAttribute.printConfingInfo] GC (qpos) Dim: " << gcDim_);
  DBG_INFO("[BaseEnvAttribute.printConfingInfo] GV (qvel) Dim: " << gvDim_);
  DBG_INFO("[BaseEnvAttribute.printConfingInfo] Actuator Dim: " << actuatorDim_);
  DBG_INFO("[BaseEnvAttribute.printConfingInfo] Joint Dim: " << jointDim_ << ", Hands Dim: " << handsDim_);
  DBG_INFO("[BaseEnvAttribute.printConfingInfo] Hands type: " << hands_type_);
}

void BaseEnvAttribute::setZeroState(){
  gc_.setZero(gcDim_); gv_.setZero(gvDim_);    
  pTarget.setZero(actuatorDim_); vTarget.setZero(actuatorDim_);  
  jointPGain.setZero(jointDim_); jointDGain.setZero(jointDim_); 
  leftHandPGain.setZero(left_hand_num_dof_); leftHandDGain.setZero(left_hand_num_dof_);
  rightHandPGain.setZero(right_hand_num_dof_); rightHandDGain.setZero(right_hand_num_dof_);
  handsPGain.setZero(handsDim_); handsDGain.setZero(handsDim_);
  fullPGain.setZero(actuatorDim_); fullDGain.setZero(actuatorDim_);
  tauCmd.setZero(actuatorDim_); 
}

void BaseEnvAttribute::setPDGain(){
  // PGain
  jointPGain      = cfg_->kP;
  leftHandPGain   = cfg_->hand_map.at(hands_type_).kp_left;
  rightHandPGain  = cfg_->hand_map.at(hands_type_).kp_right;
  handsPGain << leftHandPGain, rightHandPGain;
  Eigen::VectorXf raw_kp(actuatorDim_);
  raw_kp << jointPGain, leftHandPGain, rightHandPGain;
  fullPGain = tools::resolveCompatibilityConcat(raw_kp, joint_concat_index_);
  
  // DGain
  jointDGain      = cfg_->kD;
  leftHandDGain   = cfg_->hand_map.at(hands_type_).kd_left;
  rightHandDGain  = cfg_->hand_map.at(hands_type_).kd_right;
  handsDGain << leftHandDGain, rightHandDGain;
  Eigen::VectorXf raw_kd(actuatorDim_);
  raw_kd << jointDGain, leftHandDGain, rightHandDGain;
  fullDGain = tools::resolveCompatibilityConcat(raw_kd, joint_concat_index_);
}