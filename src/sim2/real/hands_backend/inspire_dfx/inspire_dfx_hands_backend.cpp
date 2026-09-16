// sim2/real/hands_backend/inspire_dfx/inspire_dfx_hands_backend.cpp
#include "sim2/real/hands_backend/inspire_dfx/inspire_dfx_hands_backend.h"

InspireDfxHandsBackend::InspireDfxHandsBackend(std::shared_ptr<const BaseRobotConfig> cfg)
    : BaseHandsBackend(cfg)
{

}

void InspireDfxHandsBackend::initHandsCMDChannel(){
  ChannelFactory::Instance()->Init(cfg_->domain_id); //, net_interface_.c_str()); // initialize DDS communication
  handscmd_publisher_ = std::make_unique<ChannelPublisher<HandCmd_>>(hand_cfg.left_cmd_topic);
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
  const HandState_& msg = *(const HandState_ *)message;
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
  handstate_subscriber_ = std::make_unique<ChannelSubscriber<HandState_>>(hand_cfg.left_state_topic);
  handstate_subscriber_->InitChannel(
    [this](const void *message) {
      this->HandStateHandler(message);
    }, 1
  );
}

void InspireDfxHandsBackend::stopHandsMotors(){

}

// for simulate hands
void InspireDfxHandsBackend::initSimulateChannel(){
  ChannelFactory::Instance()->Init(cfg_->domain_id); //, net_interface_.c_str()); // initialize DDS communications
  raw_left_hand_action_buffer_.SetData(CustomTypes::RobotBackendHands(left_hand_num_dof_));
  raw_right_hand_action_buffer_.SetData(CustomTypes::RobotBackendHands(right_hand_num_dof_));

  handstate_publisher_ = std::make_unique<ChannelPublisher<HandState_>>(hand_cfg.left_state_topic);
  handstate_publisher_->InitChannel();

  // create subscriber
  handscmd_subscriber_ = std::make_unique<ChannelSubscriber<HandCmd_>>(hand_cfg.left_cmd_topic);
  handscmd_subscriber_->InitChannel(
    [this](const void *message) {
      this->handsCmdHandler(message);
    }, 1
  );
}

void InspireDfxHandsBackend::handsCmdHandler(const void *message) {
  const HandCmd_& msg = *(const HandCmd_ *)message;

  CustomTypes::RobotBackendHands raw_left_hand_action;
  raw_left_hand_action = CustomTypes::RobotBackendHands(left_hand_num_dof_);
  for (int i = 0; i < left_hand_num_dof_; ++i) {
    raw_left_hand_action.joint_pos[i] = 1- msg.cmds()[right_hand_num_dof_ + i].q();
    raw_left_hand_action.joint_vel[i] = 0;
    raw_left_hand_action.kp[i]        = hand_cfg.kp_left[i];
    raw_left_hand_action.kd[i]        = hand_cfg.kd_left[i];
    raw_left_hand_action.torque[i]    = 0;
  }
  raw_left_hand_action.joint_pos[0] = 1- msg.cmds()[right_hand_num_dof_ + 5].q();
  raw_left_hand_action.joint_pos[1] = 1- msg.cmds()[right_hand_num_dof_ + 4].q();
  raw_left_hand_action.joint_pos[4] = 1- msg.cmds()[right_hand_num_dof_ + 1].q();
  raw_left_hand_action.joint_pos[5] = 1- msg.cmds()[right_hand_num_dof_ + 0].q();
  raw_left_hand_action_buffer_.SetData(raw_left_hand_action);

  CustomTypes::RobotBackendHands raw_right_hand_action;
  raw_right_hand_action = CustomTypes::RobotBackendHands(right_hand_num_dof_);
  for (int i = 0; i < right_hand_num_dof_; ++i) {
    raw_right_hand_action.joint_pos[i] = 1- msg.cmds()[i].q();
    raw_right_hand_action.joint_vel[i] = 0;
    raw_right_hand_action.kp[i]        = hand_cfg.kp_left[i];
    raw_right_hand_action.kd[i]        = hand_cfg.kd_left[i];
    raw_right_hand_action.torque[i]    = 0;
  }

  raw_right_hand_action.joint_pos[0] = 1- msg.cmds()[5].q();
  raw_right_hand_action.joint_pos[1] = 1- msg.cmds()[4].q();
  raw_right_hand_action.joint_pos[4] = 1- msg.cmds()[1].q();
  raw_right_hand_action.joint_pos[5] = 1- msg.cmds()[0].q();
  raw_right_hand_action_buffer_.SetData(raw_right_hand_action);
}

void InspireDfxHandsBackend::publishHandstate(const CustomTypes::RobotBackendRawHandState& raw_hand_state) {
  HandState_ hand_state {};
  hand_state.states().resize(hand_cfg.hands_num);
  
  int hands_num = handsDim_;
  for (int i = 0; i < hands_num; ++i) {
    int mapped_i = (i < hands_num / 2) ? (i + hands_num / 2) : (i - hands_num / 2); // swap left and right hand
    hand_state.states()[i].q() = raw_hand_state.hand_pos[i];
  }
  handstate_publisher_->Write(hand_state);
}

