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



