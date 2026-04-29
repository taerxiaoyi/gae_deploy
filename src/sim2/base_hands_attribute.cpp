// ===== src/sim2/base_hands_attribute.cpp =====
#include "sim2/base_hands_attribute.h"

BaseHandsAttribute::BaseHandsAttribute(std::shared_ptr<const BaseRobotConfig> cfg)
    : cfg_(cfg)
{
  hands_type_ = cfg->hands_type;
  hand_cfg    = cfg->getHandsConfig(hands_type_);
  handsDim_   = (hand_cfg.hands_num);
  left_hand_num_dof_   = hand_cfg.left_hand_num_dof;
  right_hand_num_dof_  = hand_cfg.right_hand_num_dof;
  joint_concat_index_  = hand_cfg.joint_concat_index;
  joint_split_index_   = hand_cfg.joint_split_index;
}
