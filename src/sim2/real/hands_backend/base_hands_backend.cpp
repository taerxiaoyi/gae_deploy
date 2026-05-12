// ===== src/sim2/real/hands_backend/base_hand_backend.cpp =====
#include "sim2/real/hands_backend/base_hands_backend.h"

BaseHandsBackend::BaseHandsBackend(std::shared_ptr<const BaseRobotConfig> cfg)
: BaseHandsAttribute(cfg)
{
  initHandsGripAction();
  hands_action_table_["dex3"] = {
    {
      {dex3_open_hands_left, dex3_close_fingers_left},
      {dex3_open_hands_left_normalize, dex3_open_hands_right_normalize}
    },    
    {
      {dex3_close_fingers_left, dex3_close_fingers_right},
      {dex3_close_fingers_left_normalize, dex3_close_fingers_right_normalize}
    },
    {
      {dex3_close_hands_left, dex3_close_hands_right},
      {dex3_close_hands_left_normalize, dex3_close_hands_right_normalize}
    },
    {
      {dex3_grip_hands_left, dex3_grip_hands_right},
      {dex3_grip_hands_left_normalize, dex3_grip_hands_right_normalize}
    }
  };

  hands_action_table_["wuji"] = {
    {
      {wuji_open_hands_left, wuji_open_hands_right},
      {wuji_open_hands_left_normalize, wuji_open_hands_right_normalize}
    },
    {
      {wuji_close_fingers_left, wuji_close_fingers_right},
      {wuji_close_fingers_left_normalize, wuji_close_fingers_right_normalize}
    },
    {
      {wuji_close_hands_left, wuji_close_hands_right},
      {wuji_close_hands_left_normalize, wuji_close_hands_right_normalize}
    },
    {
      {wuji_grip_hands_left, wuji_grip_hands_right},
      {wuji_grip_hands_left_normalize, wuji_grip_hands_right_normalize}
    }
  };

  hands_action_table_["inspire_dfx"] = {
    {
      {inspire_open_hands_left, inspire_open_hands_right},
      {inspire_open_hands_left_normalize, inspire_open_hands_right_normalize}
    },
    {
      {inspire_close_fingers_left, inspire_close_fingers_right},
      {inspire_close_fingers_left_normalize, inspire_close_fingers_right_normalize}
    },
    {
      {inspire_close_hands_left, inspire_close_hands_right},
      {inspire_close_hands_left_normalize, inspire_close_hands_right_normalize}
    },
    {
      {inspire_grip_hands_left, inspire_grip_hands_right},
      {inspire_grip_hands_left_normalize, inspire_grip_hands_right_normalize}
    }
  };

  hands_action_table_["brainco_revo2"] = {
    {
      {revo2_open_hands_left, revo2_open_hands_right},
      {revo2_open_hands_left_normalize, revo2_open_hands_right_normalize}
    },
    {
      {revo2_close_fingers_left, revo2_close_fingers_right},
      {revo2_close_fingers_left_normalize, revo2_close_fingers_right_normalize}
    },
    {
      {revo2_close_hands_left, revo2_close_hands_right},
      {revo2_close_hands_left_normalize, revo2_close_hands_right_normalize}
    },
    {
      {revo2_grip_hands_left, revo2_grip_hands_right},
      {revo2_grip_hands_left_normalize, revo2_grip_hands_right_normalize}
    }
  };
}

void BaseHandsBackend::initHandsGripAction(){
  auto initGrip = [this](
      float* grip_left,
      float* grip_right,
      float* grip_left_normalize,
      float* grip_right_normalize,
      const float* min_left,
      const float* max_left,
      const float* min_right,
      const float* max_right
  ){
    for (int i = 0; i < handsDim_ / 2; ++i) {
      grip_left[i]  = 0.5f * (min_left[i] + max_left[i]);
      grip_right[i] = 0.5f * (min_right[i] + max_right[i]);
      grip_left_normalize[i]  = 0.5f;
      grip_right_normalize[i] = 0.5f;
    }
  };

  initGrip(
      dex3_grip_hands_left,
      dex3_grip_hands_right,
      dex3_grip_hands_left_normalize,
      dex3_grip_hands_right_normalize,
      dex3_minLimits_left,
      dex3_maxLimits_left,
      dex3_minLimits_right,
      dex3_maxLimits_right
  );

  initGrip(
      wuji_grip_hands_left,
      wuji_grip_hands_right,
      wuji_grip_hands_left_normalize,
      wuji_grip_hands_right_normalize,
      wuji_minLimits_left,
      wuji_maxLimits_left,
      wuji_minLimits_right,
      wuji_maxLimits_right
  );

  initGrip(
      inspire_grip_hands_left,
      inspire_grip_hands_right,
      inspire_grip_hands_left_normalize,
      inspire_grip_hands_right_normalize,
      inspire_minLimits_left,
      inspire_maxLimits_left,
      inspire_minLimits_right,
      inspire_maxLimits_right
  );

  initGrip(
      revo2_grip_hands_left,
      revo2_grip_hands_right,
      revo2_grip_hands_left_normalize,
      revo2_grip_hands_right_normalize,
      revo2_minLimits_left,
      revo2_maxLimits_left,
      revo2_minLimits_right,
      revo2_maxLimits_right
  );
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

void BaseHandsBackend::getHandsActionPrt(CustomHandsActionType type, const float*& L, const float*& R){
  const auto& table = hands_action_table_.at(hands_type_);
  int idx = cfg_->normalize_hands_input ? 1 : 0;

  if (type == CustomHandsActionType::Open){
    L = table.open[idx].left;
    R = table.open[idx].right;
  } else if (type == CustomHandsActionType::CloseFingers) {
    L = table.close_fingers[idx].left;
    R = table.close_fingers[idx].right;
  } else if (type == CustomHandsActionType::CloseHands) {
    L = table.close_hands[idx].left;
    R = table.close_hands[idx].right;
  } else if (type == CustomHandsActionType::GripHands) {
    L = table.grip_hands[idx].left;
    R = table.grip_hands[idx].right;
  }
}

void BaseHandsBackend::applyHandsAction(CustomTypes::RobotBackendHands& hands, const float*& L, const float*& R){
  auto& pos  = hands.joint_pos;
  auto left  = pos.head(left_hand_num_dof_);
  auto right = pos.tail(right_hand_num_dof_);

  for (int i = 0; i < handsDim_ / 2; ++i) {
    left[i]  = L[i];
    right[i] = R[i];
  }
}

void BaseHandsBackend::setMocapHandsAction(CustomTypes::RobotBackendHands& hands, CustomHandsActionType type){
  const float *L = nullptr;
  const float *R = nullptr;

  getHandsActionPrt(type, L, R);
  applyHandsAction(hands, L, R);
}

void BaseHandsBackend::getMocapOpenHandsAction(CustomTypes::RobotBackendHands& hands){
  setMocapHandsAction(hands, CustomHandsActionType::Open);
}

void BaseHandsBackend::getMocapCloseFingersAction(CustomTypes::RobotBackendHands& hands){
  setMocapHandsAction(hands, CustomHandsActionType::CloseFingers);
}

void BaseHandsBackend::getMocapCloseHandsAction(CustomTypes::RobotBackendHands& hands){
  setMocapHandsAction(hands, CustomHandsActionType::CloseHands);
}

void BaseHandsBackend::getMocapGripHandsAction(CustomTypes::RobotBackendHands& hands){
  setMocapHandsAction(hands, CustomHandsActionType::GripHands);
}

