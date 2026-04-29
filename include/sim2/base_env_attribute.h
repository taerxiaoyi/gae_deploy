// ===== include/sim2/base_env_attribute.h =====
#pragma once

#include "sim2/base_hands_attribute.h"

class BaseEnvAttribute: public BaseHandsAttribute {
public:
  BaseEnvAttribute(std::shared_ptr<const BaseRobotConfig> cfg);
  void initAttribute();
  void computeModelDimensions();
  void printConfingInfo();
  void setZeroState();
  void setPDGain();

protected:
  std::string robotName_;
  float control_dt_, simulation_dt_;  
  int gcDim_, gvDim_, jointDim_, actuatorDim_;
  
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
};
