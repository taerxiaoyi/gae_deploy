// sim2/real/hands_backend/brainco_revo2/brainco_revo2_hands_backend.cpp
#include "sim2/real/hands_backend/brainco_revo2/brainco_revo2_hands_backend.h"

BraincoRevo2HandsBackend::BraincoRevo2HandsBackend(std::shared_ptr<const BaseRobotConfig> cfg)
    : BaseHandsBackend(cfg)
{

}

void BraincoRevo2HandsBackend::initHandsCMDChannel(){
  ChannelFactory::Instance()->Init(cfg_->domain_id); //, net_interface_.c_str()); // initialize DDS communication
  leftHandcmd_publisher_ = std::make_unique<ChannelPublisher<BrainCoHandCmd_>>(hand_cfg.left_cmd_topic);
  leftHandcmd_publisher_->InitChannel();

  rightHandcmd_publisher_ = std::make_unique<ChannelPublisher<BrainCoHandCmd_>>(hand_cfg.right_cmd_topic);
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
  const BrainCoHandState_& msg = *(const BrainCoHandState_ *)message;
  for (int i = 0; i < left_hand_num_dof_; ++i) {
    raw_hand_state_.hand_pos[i] = msg.q().at(i);
  }
  raw_hands_state_buffer_.SetData(raw_hand_state_);
}

void BraincoRevo2HandsBackend::rightHandStateHandler(const void *message) {
  const BrainCoHandState_& msg = *(const BrainCoHandState_ *)message;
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
  leftHandstate_subscriber_  = std::make_unique<ChannelSubscriber<BrainCoHandState_>>(hand_cfg.left_state_topic);
  leftHandstate_subscriber_->InitChannel(
    [this](const void *message) {
      this->leftHandStateHandler(message);
    }, 1
  );
  
  rightHandstate_subscriber_ = std::make_unique<ChannelSubscriber<BrainCoHandState_>>(hand_cfg.right_state_topic);
  rightHandstate_subscriber_->InitChannel(
    [this](const void *message) {
      this->rightHandStateHandler(message);
    }, 1
  );
}

void BraincoRevo2HandsBackend::stopHandsMotors() {

}




