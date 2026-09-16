// sim2/real/hands_backend/brainco_revo2/brainco_revo2_hands_backend.cpp
#include "sim2/real/hands_backend/brainco_revo2/brainco_revo2_hands_backend.h"

BraincoRevo2HandsBackend::BraincoRevo2HandsBackend(std::shared_ptr<const BaseRobotConfig> cfg)
    : BaseHandsBackend(cfg)
{

}

void BraincoRevo2HandsBackend::initHandsCMDChannel(){
  ChannelFactory::Instance()->Init(cfg_->domain_id); //, net_interface_.c_str()); // initialize DDS communication
  leftHandcmd_publisher_ = std::make_unique<ChannelPublisher<HandCmd_>>(hand_cfg.left_cmd_topic);
  leftHandcmd_publisher_->InitChannel();

  rightHandcmd_publisher_ = std::make_unique<ChannelPublisher<HandCmd_>>(hand_cfg.right_cmd_topic);
  rightHandcmd_publisher_->InitChannel();
}

void BraincoRevo2HandsBackend::sendHandCmd(const CustomTypes::RobotBackendHands& hands) {
  BaseHandsBackend::parseHandsCMD(hands);
  for (int i = 0; i < handsDim_ / 2; ++i) {
    leftHand_cmd_.q().at(i)  = left_hand_pos_[i];
    rightHand_cmd_.q().at(i) = right_hand_pos_[i];
  }
  
  leftHandcmd_publisher_->Write(leftHand_cmd_);
  rightHandcmd_publisher_->Write(rightHand_cmd_);
}

void BraincoRevo2HandsBackend::leftHandStateHandler(const void *message) {
  const HandState_& msg = *(const HandState_ *)message;
  for (int i = 0; i < left_hand_num_dof_; ++i) {
    raw_hand_state_.hand_pos[i] = msg.q().at(i);
  }
  raw_hands_state_buffer_.SetData(raw_hand_state_);
}

void BraincoRevo2HandsBackend::rightHandStateHandler(const void *message) {
  const HandState_& msg = *(const HandState_ *)message;
  for (int i = 0; i < right_hand_num_dof_; ++i) {
    raw_hand_state_.hand_pos[i + left_hand_num_dof_] = msg.q().at(i);
  }
  raw_hands_state_buffer_.SetData(raw_hand_state_);
}

void BraincoRevo2HandsBackend::initHandsChannel() {
  ChannelFactory::Instance()->Init(cfg_->domain_id); //, net_interface_.c_str()); // initialize DDS communications

  initHandsCMDChannel();
  if(cfg_->enable_collection_pub) {
    initHandStateChannel();
    BaseHandsBackend::initCollectionHandsFramePublisher();
  }
}

void BraincoRevo2HandsBackend::initHandStateChannel() {
  leftHandstate_subscriber_  = std::make_unique<ChannelSubscriber<HandState_>>(hand_cfg.left_state_topic);
  leftHandstate_subscriber_->InitChannel(
    [this](const void *message) {
      this->leftHandStateHandler(message);
    }, 1
  );
  
  rightHandstate_subscriber_ = std::make_unique<ChannelSubscriber<HandState_>>(hand_cfg.right_state_topic);
  rightHandstate_subscriber_->InitChannel(
    [this](const void *message) {
      this->rightHandStateHandler(message);
    }, 1
  );
}

void BraincoRevo2HandsBackend::stopHandsMotors() {

}

// for simulate hands
void BraincoRevo2HandsBackend::initSimulateChannel(){
  ChannelFactory::Instance()->Init(cfg_->domain_id); //, net_interface_.c_str()); // initialize DDS communications
  raw_left_hand_action_buffer_.SetData(CustomTypes::RobotBackendHands(hand_cfg.left_hand_num_dof));
  raw_right_hand_action_buffer_.SetData(CustomTypes::RobotBackendHands(hand_cfg.right_hand_num_dof));

  leftHandstate_publisher_ = std::make_unique<ChannelPublisher<HandState_>>(hand_cfg.left_state_topic);
  leftHandstate_publisher_->InitChannel();

  rightHandstate_publisher_ = std::make_unique<ChannelPublisher<HandState_>>(hand_cfg.right_state_topic);
  rightHandstate_publisher_->InitChannel();

  // create subscriber
  leftHandcmd_subscriber_ = std::make_unique<ChannelSubscriber<HandCmd_>>(hand_cfg.left_cmd_topic);
  leftHandcmd_subscriber_->InitChannel(
    [this](const void *message) {
      this->leftHandCmdHandler(message);
    }, 1
  );

  rightHandcmd_subscriber_ = std::make_unique<ChannelSubscriber<HandCmd_>>(hand_cfg.right_cmd_topic);
  rightHandcmd_subscriber_->InitChannel(
    [this](const void *message) {
      this->rightHandCmdHandler(message);
    }, 1
  );
}

void BraincoRevo2HandsBackend::leftHandCmdHandler(const void *message) {
  const HandCmd_& msg = *(const HandCmd_ *)message;

  CustomTypes::RobotBackendHands raw_action;
  raw_action = CustomTypes::RobotBackendHands(hand_cfg.left_hand_num_dof);
  for (int i = 0; i < hand_cfg.left_hand_num_dof; ++i) {
    raw_action.joint_pos[i] = msg.q().at(i);
    raw_action.joint_vel[i] = 0;
    raw_action.kp[i]        = hand_cfg.kp_left[i];
    raw_action.kd[i]        = hand_cfg.kd_left[i];
    raw_action.torque[i]    = 0;
  }

  raw_left_hand_action_buffer_.SetData(raw_action);
}

void BraincoRevo2HandsBackend::rightHandCmdHandler(const void *message) {
  const HandCmd_& msg = *(const HandCmd_ *)message;

  CustomTypes::RobotBackendHands raw_action;
  raw_action = CustomTypes::RobotBackendHands(hand_cfg.right_hand_num_dof);
  for (int i = 0; i < hand_cfg.right_hand_num_dof; ++i) {
    raw_action.joint_pos[i] = msg.q().at(i);
    raw_action.joint_vel[i] = 0;
    raw_action.kp[i]        = hand_cfg.kp_right[i];
    raw_action.kd[i]        = hand_cfg.kd_right[i];
    raw_action.torque[i]    = 0;
  }

  raw_right_hand_action_buffer_.SetData(raw_action);
}

void BraincoRevo2HandsBackend::publishHandstate(const CustomTypes::RobotBackendRawHandState& raw_hand_state) {
  auto left_hand_pos  = raw_hand_state.hand_pos.segment(0, left_hand_num_dof_);
  auto right_hand_pos = raw_hand_state.hand_pos.segment(left_hand_num_dof_, right_hand_num_dof_);

  HandState_ left_hand_state {};
  for (int i = 0; i < left_hand_num_dof_; i++) {
    left_hand_state.q().at(i) = left_hand_pos[i];
  }
  leftHandstate_publisher_->Write(left_hand_state);

  HandState_ right_hand_state {};
  for (int i = 0; i < left_hand_num_dof_; i++) {
    right_hand_state.q().at(i) = right_hand_pos[i];
  }
  rightHandstate_publisher_->Write(right_hand_state);
}




