// ===== src/sim2/real/hands_backend/base_hand_backend.cpp =====
#include "sim2/real/hands_backend/base_hands_backend.h"

BaseHandsBackend::BaseHandsBackend(std::shared_ptr<const BaseRobotConfig> cfg)
: BaseHandsAttribute(cfg)
{
  
}

void BaseHandsBackend::getHandsLimits(const float*& min_left, const float*& max_left, const float*& min_right, const float*& max_right) const {
  if (cfg_->normalize_hands_input){
    getCommonHandsLimits(min_left, max_left, min_right, max_right);
  } else {
    getRealHandsLimits(min_left, max_left, min_right, max_right);
  }
}

void BaseHandsBackend::getCommonHandsLimits(const float*& min_left, const float*& max_left, const float*& min_right, const float*& max_right) const {
  min_left  = common_minLimits_left;
  max_left  = common_maxLimits_left;
  min_right = common_minLimits_right;
  max_right = common_maxLimits_right;
}

void BaseHandsBackend::getRealHandsLimits(const float*& min_left, const float*& max_left, const float*& min_right, const float*& max_right) const {
  if (hands_type_ == "dex3"){
    min_left  = dex3_minLimits_left;
    max_left  = dex3_maxLimits_left;
    min_right = dex3_minLimits_right;
    max_right = dex3_maxLimits_right;
  } else if (hands_type_ == "inspire_dfx") {
    min_left  = inspire_minLimits_left;
    max_left  = inspire_maxLimits_left;
    min_right = inspire_minLimits_right;
    max_right = inspire_maxLimits_right;
  } else if (hands_type_ == "wuji") {
    min_left  = wuji_minLimits_left;
    max_left  = wuji_maxLimits_left;
    min_right = wuji_minLimits_right;
    max_right = wuji_maxLimits_right;
  } else if (hands_type_ == "brainco_revo2") {
    min_left  = revo2_minLimits_left;
    max_left  = revo2_maxLimits_left;
    min_right = revo2_minLimits_right;
    max_right = revo2_maxLimits_right;
  }
}

void BaseHandsBackend::processHandsAction(CustomTypes::RobotBackendHands& hands){
  auto& pos  = hands.joint_pos;
  auto left  = pos.head(left_hand_num_dof_);
  auto right = pos.tail(right_hand_num_dof_);

  const float* Lmin;
  const float* Lmax;
  const float* Rmin;
  const float* Rmax;
  getRealHandsLimits(Lmin, Lmax, Rmin, Rmax);

  // FRC_HIGHLIGHT("[Before]" << hands.joint_pos.transpose());
  if (cfg_->normalize_hands_input){
    for (int i = 0; i < handsDim_ / 2; ++i) {
      left[i]  = tools::map01ToJoint(left[i], Lmin[i], Lmax[i], hand_cfg.reversed);
      right[i] = tools::map01ToJoint(right[i], Rmin[i], Rmax[i], hand_cfg.reversed);
    }
  }

  for (int i = 0; i < handsDim_/ 2; ++i) {
    left[i]  = tools::clip(left[i], Lmin[i], Lmax[i]);
    right[i] = tools::clip(right[i], Rmin[i], Rmax[i]);
  }
  // FRC_HIGHLIGHT("[After]" << hands.joint_pos.transpose());
}

void BaseHandsBackend::getMocapCloseFingersAction(CustomTypes::RobotBackendHands& hands){
  auto& pos  = hands.joint_pos;
  auto left  = pos.head(left_hand_num_dof_);
  auto right = pos.tail(right_hand_num_dof_);
  
  const float* Lmin;
  const float* Lmax;
  const float* Rmin;
  const float* Rmax;
  getHandsLimits(Lmin, Lmax, Rmin, Rmax);

  if(cfg_->normalize_hands_input){
    if(hands_type_ == "brainco_revo2") {
      for (int i = 0; i < handsDim_ / 2; ++i) {
        left[i]  = revo2_close_fingers_left_normalize[i];
        right[i] = revo2_close_fingers_right_normalize[i];
      }
    } else if (hands_type_ == "dex3"){
      for (int i = 0; i < handsDim_ / 2; ++i) {
        left[i]  = dex3_close_fingers_left_normalize[i];
        right[i] = dex3_close_fingers_right_normalize[i];
      }
    } else if (hands_type_ == "wuji"){
      for (int i = 0; i < handsDim_ / 2; ++i) {
        left[i]  = Lmax[i];
        right[i] = Rmax[i];
      }
    } 
  } else {
    if(hands_type_ == "brainco_revo2") {
      for (int i = 0; i < handsDim_ / 2; ++i) {
        left[i]  = revo2_close_fingers_left[i];
        right[i] = revo2_close_fingers_right[i];
      }
    } else if (hands_type_ == "dex3"){
      for (int i = 0; i < handsDim_ / 2; ++i) {
        left[i]  = dex3_close_fingers_left[i];
        right[i] = dex3_close_fingers_right[i];
      }
    } else if (hands_type_ == "wuji"){
      for (int i = 0; i < handsDim_ / 2; ++i) {
        left[i]  = Lmax[i];
        right[i] = Rmax[i];
      }
    } 
  }
}

void BaseHandsBackend::getMocapCloseHandsAction(CustomTypes::RobotBackendHands& hands){
  auto& pos  = hands.joint_pos;
  auto left  = pos.head(left_hand_num_dof_);
  auto right = pos.tail(right_hand_num_dof_);
  
  const float* Lmin;
  const float* Lmax;
  const float* Rmin;
  const float* Rmax;
  getHandsLimits(Lmin, Lmax, Rmin, Rmax);

  if(cfg_->normalize_hands_input){
    if(hands_type_ == "brainco_revo2") {
      for (int i = 0; i < handsDim_ / 2; ++i) {
        left[i]  = revo2_close_hands_left_normalize[i];
        right[i] = revo2_close_hands_right_normalize[i];
      }
    } else if (hands_type_ == "dex3"){
      for (int i = 0; i < handsDim_ / 2; ++i) {
        left[i]  = dex3_close_hands_left_normalize[i];
        right[i] = dex3_close_hands_right_normalize[i];
      }
    } else if (hands_type_ == "wuji"){
      for (int i = 0; i < handsDim_ / 2; ++i) {
        left[i]  = Lmax[i];
        right[i] = Rmax[i];
      }
    } 
  } else {
    if(hands_type_ == "brainco_revo2") {
      for (int i = 0; i < handsDim_ / 2; ++i) {
        left[i]  = revo2_close_hands_left[i];
        right[i] = revo2_close_hands_right[i];
      }
    } else if (hands_type_ == "dex3"){
      for (int i = 0; i < handsDim_ / 2; ++i) {
        left[i]  = dex3_close_hands_left[i];
        right[i] = dex3_close_hands_right[i];
      }
    } else if (hands_type_ == "wuji"){
      for (int i = 0; i < handsDim_ / 2; ++i) {
        left[i]  = Lmax[i];
        right[i] = Rmax[i];
      }
    } 
  }
}

void BaseHandsBackend::getMocapOpenHandsAction(CustomTypes::RobotBackendHands& hands){
  auto& pos  = hands.joint_pos;
  auto left  = pos.head(left_hand_num_dof_);
  auto right = pos.tail(right_hand_num_dof_);
  
  const float* Lmin;
  const float* Lmax;
  const float* Rmin;
  const float* Rmax;
  getHandsLimits(Lmin, Lmax, Rmin, Rmax);
  if (cfg_->normalize_hands_input){
    if(hands_type_ == "brainco_revo2") {
      for (int i = 0; i < handsDim_ / 2; ++i) {
        left[i]  = revo2_open_hands_left_normalize[i];
        right[i] = revo2_open_hands_right_normalize[i];
      }
    } else if (hands_type_ == "dex3"){
      for (int i = 0; i < handsDim_ / 2; ++i) {
        left[i]  = dex3_open_hands_left_normalize[i];
        right[i] = dex3_open_hands_right_normalize[i];
      }
    } else if (hands_type_ == "wuji"){
      for (int i = 0; i < handsDim_ / 2; ++i) {
        left[i]  = 0.0f;
        right[i] = 0.0f;
      }
    }
  } else {
    if(hands_type_ == "brainco_revo2") {
      for (int i = 0; i < handsDim_ / 2; ++i) {
        left[i]  = revo2_open_hands_left[i];
        right[i] = revo2_open_hands_right[i];
      }
    } else if (hands_type_ == "dex3"){
      for (int i = 0; i < handsDim_ / 2; ++i) {
        left[i]  = dex3_open_hands_left[i];
        right[i] = dex3_open_hands_right[i];
      }
    } else if (hands_type_ == "wuji"){
      for (int i = 0; i < handsDim_ / 2; ++i) {
        left[i]  = 0.0f;
        right[i] = 0.0f;
      }
    }
  }

}

void BaseHandsBackend::getMocapGripHandsAction(CustomTypes::RobotBackendHands& hands){
  auto& pos  = hands.joint_pos;
  auto left  = pos.head(left_hand_num_dof_);
  auto right = pos.tail(right_hand_num_dof_);
  
  const float* Lmin;
  const float* Lmax;
  const float* Rmin;
  const float* Rmax;
  getHandsLimits(Lmin, Lmax, Rmin, Rmax);

  if(hands_type_ == "brainco_revo2") {
    for (int i = 0; i < handsDim_ / 2; ++i) {
      left[i]  = (Lmin[i] + Lmax[i]) / 2.0f;
      right[i] = (Rmin[i] + Rmax[i]) / 2.0f;
    }
  } else if (hands_type_ == "dex3"){
    for (int i = 0; i < handsDim_ / 2; ++i) {
      left[i]  = (Lmin[i] + Lmax[i]) / 2.0f;
      right[i] = (Rmin[i] + Rmax[i]) / 2.0f;
    }
  } else if (hands_type_ == "wuji"){
    for (int i = 0; i < handsDim_ / 2; ++i) {
      left[i]  = (Lmin[i] + Lmax[i]) / 2.0f;
      right[i] = (Rmin[i] + Rmax[i]) / 2.0f;
    }
  } 
}
