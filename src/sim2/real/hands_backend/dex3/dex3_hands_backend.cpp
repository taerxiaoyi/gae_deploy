// sim2/real/hands_backend/dex3/dex3_hands_backend.cpp
#include "sim2/real/hands_backend/dex3/dex3_hands_backend.h"

Dex3HandsBackend::Dex3HandsBackend(std::shared_ptr<const BaseRobotConfig> cfg)
    : BaseHandsBackend(cfg)
{

}

void Dex3HandsBackend::initHandsCMDChannel(){
  ChannelFactory::Instance()->Init(cfg_->domain_id); //, net_interface_.c_str()); // initialize DDS communication
  leftHandcmd_publisher_ = std::make_unique<ChannelPublisher<HandCmd_>>(hand_cfg.left_cmd_topic);
  leftHandcmd_publisher_->InitChannel();

  rightHandcmd_publisher_ = std::make_unique<ChannelPublisher<HandCmd_>>(hand_cfg.right_cmd_topic);
  rightHandcmd_publisher_->InitChannel();

  leftHand_cmd_.motor_cmd().resize(left_hand_num_dof_);
  rightHand_cmd_.motor_cmd().resize(right_hand_num_dof_);
}

void Dex3HandsBackend::sendHandCmd(const CustomTypes::RobotBackendHands& hands) {
  BaseHandsBackend::parseHandsCMD(hands);
  for (int i = 0; i < handsDim_ / 2; ++i) {
    // Left hand
    {
      RIS_Mode ris_mode(i, 0x01, 0);
      uint8_t motor_mode = ris_mode.modeToUint8();
      leftHand_cmd_.motor_cmd()[i].mode(motor_mode);
      leftHand_cmd_.motor_cmd()[i].q(left_hand_pos_[i]);
      leftHand_cmd_.motor_cmd()[i].dq(left_hand_vel_[i]);
      leftHand_cmd_.motor_cmd()[i].kp(left_hand_pGain_[i]);
      leftHand_cmd_.motor_cmd()[i].kd(left_hand_dGain_[i]);
      leftHand_cmd_.motor_cmd()[i].tau(0);
    }

    // Right hand
    {
      RIS_Mode ris_mode(i, 0x01, 0);
      uint8_t motor_mode = ris_mode.modeToUint8();
      rightHand_cmd_.motor_cmd()[i].mode(motor_mode);
      rightHand_cmd_.motor_cmd()[i].q(right_hand_pos_[i]);
      rightHand_cmd_.motor_cmd()[i].dq(right_hand_vel_[i]);
      rightHand_cmd_.motor_cmd()[i].kp(right_hand_pGain_[i]);
      rightHand_cmd_.motor_cmd()[i].kd(right_hand_dGain_[i]);
      rightHand_cmd_.motor_cmd()[i].tau(0);
    }
  }

  leftHandcmd_publisher_->Write(leftHand_cmd_);
  rightHandcmd_publisher_->Write(rightHand_cmd_);
}

void Dex3HandsBackend::leftHandStateHandler(const void *message) {
  const HandState_& msg = *(const HandState_ *)message;
  for (int i = 0; i < left_hand_num_dof_; ++i) {
    raw_hand_state_.hand_pos[i] = msg.motor_state()[i].q();
  }
  raw_hands_state_buffer_.SetData(raw_hand_state_);
}

void Dex3HandsBackend::rightHandStateHandler(const void *message) {
  const HandState_& msg = *(const HandState_ *)message;
  for (int i = 0; i < right_hand_num_dof_; ++i) {
    raw_hand_state_.hand_pos[i + left_hand_num_dof_] = msg.motor_state()[i].q();
  }
  raw_hands_state_buffer_.SetData(raw_hand_state_);
}

void Dex3HandsBackend::initHandsChannel(){
  ChannelFactory::Instance()->Init(cfg_->domain_id); //, net_interface_.c_str()); // initialize DDS communications

  initHandsCMDChannel();
  if(cfg_->enable_collection_pub) {
    initHandStateChannel();
    BaseHandsBackend::initCollectionHandsFramePublisher();
  }
}

void Dex3HandsBackend::initHandStateChannel() {
  leftHandstate_subscriber_ = std::make_unique<ChannelSubscriber<HandState_>>(hand_cfg.left_state_topic);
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

void Dex3HandsBackend::stopHandsMotors(){
  for (int i = 0; i < handsDim_ / 2; ++i) {
    // Left hand
    {
      RIS_Mode ris_mode(i, 0x01, 0x01);
      uint8_t motor_mode = ris_mode.modeToUint8();
      leftHand_cmd_.motor_cmd()[i].mode(motor_mode);
      leftHand_cmd_.motor_cmd()[i].q(0);
      leftHand_cmd_.motor_cmd()[i].dq(0);
      leftHand_cmd_.motor_cmd()[i].kp(0);
      leftHand_cmd_.motor_cmd()[i].kd(0);
      leftHand_cmd_.motor_cmd()[i].tau(0);
    }

    // Right hand
    {
      RIS_Mode ris_mode(i, 0x01, 0x01);
      uint8_t motor_mode = ris_mode.modeToUint8();
      rightHand_cmd_.motor_cmd()[i].mode(motor_mode);
      rightHand_cmd_.motor_cmd()[i].q(0);
      rightHand_cmd_.motor_cmd()[i].dq(0);
      rightHand_cmd_.motor_cmd()[i].kp(0);
      rightHand_cmd_.motor_cmd()[i].kd(0);
      rightHand_cmd_.motor_cmd()[i].tau(0);
    }
  }

  leftHandcmd_publisher_->Write(leftHand_cmd_);
  rightHandcmd_publisher_->Write(rightHand_cmd_);
  usleep(1000000); 
}

// for simulate hands
void Dex3HandsBackend::initSimulateChannel(){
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

void Dex3HandsBackend::leftHandCmdHandler(const void *message) {
  const HandCmd_& msg = *(const HandCmd_ *)message;

  CustomTypes::RobotBackendHands raw_action;
  raw_action = CustomTypes::RobotBackendHands(hand_cfg.left_hand_num_dof);
  for (int i = 0; i < hand_cfg.left_hand_num_dof; ++i) {
    raw_action.joint_pos[i] = msg.motor_cmd()[i].q();
    raw_action.joint_vel[i] = msg.motor_cmd()[i].dq();
    raw_action.kp[i]        = msg.motor_cmd()[i].kp();
    raw_action.kd[i]        = msg.motor_cmd()[i].kd();
    raw_action.torque[i]    = msg.motor_cmd()[i].tau();
  }

  raw_left_hand_action_buffer_.SetData(raw_action);
}

void Dex3HandsBackend::rightHandCmdHandler(const void *message) {
  const HandCmd_& msg = *(const HandCmd_ *)message;

  CustomTypes::RobotBackendHands raw_action;
  raw_action = CustomTypes::RobotBackendHands(hand_cfg.right_hand_num_dof);
  for (int i = 0; i < hand_cfg.right_hand_num_dof; ++i) {
    raw_action.joint_pos[i] = msg.motor_cmd()[i].q();
    raw_action.joint_vel[i] = msg.motor_cmd()[i].dq();
    raw_action.kp[i]        = msg.motor_cmd()[i].kp();
    raw_action.kd[i]        = msg.motor_cmd()[i].kd();
    raw_action.torque[i]    = msg.motor_cmd()[i].tau();
  }

  raw_right_hand_action_buffer_.SetData(raw_action);
}

void Dex3HandsBackend::publishHandstate(const CustomTypes::RobotBackendRawHandState& raw_hand_state) {
  auto left_hand_pos  = raw_hand_state.hand_pos.segment(0, left_hand_num_dof_);
  auto right_hand_pos = raw_hand_state.hand_pos.segment(left_hand_num_dof_, right_hand_num_dof_);

  HandState_ left_hand_state {};
  left_hand_state.motor_state().resize(left_hand_num_dof_);
  for (int i = 0; i < left_hand_num_dof_; i++) {
    left_hand_state.motor_state()[i].q() = left_hand_pos[i];
  }
  leftHandstate_publisher_->Write(left_hand_state);

  HandState_ right_hand_state {};
  right_hand_state.motor_state().resize(right_hand_num_dof_);
  for (int i = 0; i < left_hand_num_dof_; i++) {
    right_hand_state.motor_state()[i].q() = right_hand_pos[i];
  }
  rightHandstate_publisher_->Write(right_hand_state);
}
