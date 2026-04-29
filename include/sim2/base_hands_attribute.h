// ===== include/sim2/base_hands_attribute.h =====
#pragma once

#include "config/BaseRobotConfig.h"
#include "utility/tools.h"

class BaseHandsAttribute {
public:
  BaseHandsAttribute(std::shared_ptr<const BaseRobotConfig> cfg);

protected:
  std::shared_ptr<const BaseRobotConfig> cfg_;
  
  // hands related
  HandConfig hand_cfg;
  std::string hands_type_;
  int handsDim_, left_hand_num_dof_, right_hand_num_dof_;
  Eigen::VectorXi joint_concat_index_;
  std::unordered_map<std::string, Eigen::VectorXi> joint_split_index_;
};
