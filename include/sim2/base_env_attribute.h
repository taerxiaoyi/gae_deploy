// ===== include/sim2/base_env_attribute.h =====
#pragma once

#include "config/BaseRobotConfig.h"
#include "utility/tools.h"

class BaseEnvAttribute{
public:
  BaseEnvAttribute(std::shared_ptr<const BaseRobotConfig> cfg);
  void initAttribute();
  void computeModelDimensions();
  void loadHandsConfig();
  void printConfingInfo();
  void setZeroState();
  void setPDGain();

protected:
  std::shared_ptr<const BaseRobotConfig> cfg_;
  std::string robotName_, hands_type_;
  float control_dt_, simulation_dt_;  
  int gcDim_, gvDim_, jointDim_, handsDim_, actuatorDim_;
  
  Eigen::VectorXf gc_, gv_, joint_torques_;
  Eigen::VectorXf pTarget, vTarget;
  Eigen::VectorXf fullPGain, fullDGain;
  Eigen::VectorXf jointPTarget, jointVTarget;
  Eigen::VectorXf jointPGain, jointDGain;
  Eigen::VectorXf handsPTarget, handsVTarget;
  Eigen::VectorXf handsPGain, handsDGain;
  Eigen::VectorXf leftHandPGain, leftHandDGain;
  Eigen::VectorXf rightHandPGain, rightHandDGain;
  Eigen::VectorXf tauCmd;

  // hands related
  HandConfig hand_cfg;
  int left_hand_num_dof_, right_hand_num_dof_;
  Eigen::VectorXi joint_concat_index_;
  std::unordered_map<std::string, Eigen::VectorXi> joint_split_index_;
};
