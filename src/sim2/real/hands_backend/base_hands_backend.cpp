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

  initHandState();
}

void BaseHandsBackend::initHandState(){
  if (handsDim_ <= 0) return;
  raw_hand_state_ = CustomTypes::RobotBackendRawHandState(handsDim_);
  raw_hands_state_buffer_.SetData(raw_hand_state_);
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
    if (hand_selection_ == "left") {
      left[i]  = L[i];
    } else if (hand_selection_ == "right") {
      right[i] = R[i];
    } else {
      left[i]  = L[i];
      right[i] = R[i];
    }
  }
}

void BaseHandsBackend::setMocapHandsAction(CustomTypes::RobotBackendHands& hands, CustomHandsActionType type){
  const float *L = nullptr;
  const float *R = nullptr;

  getHandsActionPrt(type, L, R);
  applyHandsAction(hands, L, R);
}

void BaseHandsBackend::setHandSelection(const std::string& hand_selection) {
  hand_selection_ = hand_selection;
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

void BaseHandsBackend::parseHandsCMD(const CustomTypes::RobotBackendHands& hands) {
  if (cfg_->enable_collection_pub) publishCollectionHandsFrame(hands);
  
  const int left_offset  = cfg_->hands_order_reversed ? right_hand_num_dof_ : 0;
  const int right_offset = cfg_->hands_order_reversed ? 0 : left_hand_num_dof_;

  left_hand_pos_    = hands.joint_pos.segment(left_offset, left_hand_num_dof_);
  right_hand_pos_   = hands.joint_pos.segment(right_offset, right_hand_num_dof_);

  left_hand_vel_    = hands.joint_vel.segment(left_offset, left_hand_num_dof_);
  right_hand_vel_   = hands.joint_vel.segment(right_offset, right_hand_num_dof_);

  left_hand_pGain_  = hands.kp.segment(left_offset, left_hand_num_dof_);
  right_hand_pGain_ = hands.kp.segment(right_offset, right_hand_num_dof_);

  left_hand_dGain_  = hands.kd.segment(left_offset, left_hand_num_dof_);
  right_hand_dGain_ = hands.kd.segment(right_offset, right_hand_num_dof_);
}

void BaseHandsBackend::initCollectionHandsFramePublisher() {
  custom::ChannelFactory::Instance()->Init(cfg_->mocap_domain_id);
  hands_cmd_publisher_ = std::make_unique<custom::ChannelPublisher<MocapUEHandData_Msg>>(cfg_->hands_cmd_topic, &MocapUEHandData_Msg_desc);
  hands_cmd_publisher_->InitChannel();

  hands_cmd_msg_.dof    = hand_cfg.hands_num;
  hands_cmd_msg_.handid = hand_cfg.hand_id;

  hands_state_publisher_ = std::make_unique<custom::ChannelPublisher<MocapUEHandData_Msg>>(cfg_->hands_state_topic, &MocapUEHandData_Msg_desc);
  hands_state_publisher_->InitChannel();

  hands_state_msg_.dof    = hand_cfg.hands_num;
  hands_state_msg_.handid = hand_cfg.hand_id;

  collection_hands_frame_publisher_ = std::make_unique<custom::ChannelPublisher<CollectionHandsFrame_Msg>>(cfg_->collection_hands_frame_topic, &CollectionHandsFrame_Msg_desc);
  collection_hands_frame_publisher_->InitChannel();

  DBG_INFO("[BaseHandsBackend.initCollectionHandsFramePublisher] init hands cmd and state publisher with hands type: " << hands_type_);
}

void BaseHandsBackend::publishCollectionHandsFrame(const CustomTypes::RobotBackendHands& hands) {
  for (int i = 0; i < handsDim_; i ++) hands_state_msg_.joints[i] = raw_hands_state_buffer_.GetCopy().hand_pos[i];
  hands_state_publisher_->Write(hands_state_msg_);

  for (int i = 0; i < handsDim_; i ++) hands_cmd_msg_.joints[i] = hands.joint_pos[i];
  hands_cmd_publisher_->Write(hands_cmd_msg_);
  
  collection_hands_frame_msg_.frame_id    = frame_id++;
  collection_hands_frame_msg_.timestamp   = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
  collection_hands_frame_msg_.hands_cmd   = hands_cmd_msg_;
  collection_hands_frame_msg_.hands_state = hands_state_msg_;
  collection_hands_frame_publisher_->Write(collection_hands_frame_msg_);
}

bool BaseHandsBackend::getRawHandState(CustomTypes::RobotBackendRawHandState& out) {
  out = raw_hands_state_buffer_.GetCopy();
  return true;
}

bool BaseHandsBackend::getRawHandAction(CustomTypes::RobotBackendHands& out) {
  auto left  = raw_left_hand_action_buffer_.GetCopy();
  auto right = raw_right_hand_action_buffer_.GetCopy();

  for (int i = 0; i < left_hand_num_dof_; ++i) {
    out.joint_pos[i] = left.joint_pos[i];
    out.joint_vel[i] = left.joint_vel[i];
    out.kp[i]        = left.kp[i];
    out.kd[i]        = left.kd[i];
    out.torque[i]    = left.torque[i];
  }

  for (int i = 0; i < right_hand_num_dof_; ++i) {
    out.joint_pos[left_hand_num_dof_ + i] = right.joint_pos[i];
    out.joint_vel[left_hand_num_dof_ + i] = right.joint_vel[i];
    out.kp[left_hand_num_dof_ + i]        = right.kp[i];
    out.kd[left_hand_num_dof_ + i]        = right.kd[i];
    out.torque[left_hand_num_dof_ + i]    = right.torque[i];
  }

  return true;
}


