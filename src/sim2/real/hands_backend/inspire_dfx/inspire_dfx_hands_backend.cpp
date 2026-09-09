// sim2/real/hands_backend/inspire_dfx/inspire_dfx_hands_backend.cpp
#include "sim2/real/hands_backend/inspire_dfx/inspire_dfx_hands_backend.h"

InspireDfxHandsBackend::InspireDfxHandsBackend(std::shared_ptr<const BaseRobotConfig> cfg)
    : BaseHandsBackend(cfg)
{

}

void InspireDfxHandsBackend::initHandsCMDChannel(){
  ChannelFactory::Instance()->Init(cfg_->domain_id); //, net_interface_.c_str()); // initialize DDS communication
  handscmd_publisher_ = std::make_unique<ChannelPublisher<MotorCmds_>>(hand_cfg.left_cmd_topic);
  handscmd_publisher_->InitChannel();

  hands_cmd_.cmds().resize(hand_cfg.hands_num);
}

void InspireDfxHandsBackend::sendHandCmd(const CustomTypes::RobotBackendHands& hands) {
  BaseHandsBackend::parseHandsCMD(hands);

  for (int i = 0; i < handsDim_ / 2; ++i) {
    hands_cmd_.cmds()[i].q()   = right_hand_pos_[i];
    hands_cmd_.cmds()[i + left_hand_num_dof_].q() = left_hand_pos_[i];
  }
  handscmd_publisher_->Write(hands_cmd_);
}

void InspireDfxHandsBackend::HandStateHandler(const void *message) {
  const MotorStates_& msg = *(const MotorStates_ *)message;
  int hands_num = handsDim_;
  for (int i = 0; i < hands_num; ++i) {
    int mapped_i = (i < hands_num / 2) ? (i + hands_num / 2) : (i - hands_num / 2); // swap left and right hand
    raw_hand_state_.hand_pos[i] = msg.states()[mapped_i].q();
  }
  raw_hands_state_buffer_.SetData(raw_hand_state_);
}

void InspireDfxHandsBackend::initHandsChannel(){
  ChannelFactory::Instance()->Init(cfg_->domain_id); //, net_interface_.c_str()); // initialize DDS communications

  initHandsCMDChannel();
  if(cfg_->enable_collection_pub) {
    initHandStateChannel();
    BaseHandsBackend::initCollectionHandsFramePublisher();
  }
}

void InspireDfxHandsBackend::initHandStateChannel(){
  handstate_subscriber_ = std::make_unique<ChannelSubscriber<MotorStates_>>(hand_cfg.left_state_topic);
  handstate_subscriber_->InitChannel(
    [this](const void *message) {
      this->HandStateHandler(message);
    }, 1
  );
}

void InspireDfxHandsBackend::stopHandsMotors(){

}



