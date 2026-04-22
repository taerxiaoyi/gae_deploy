// sim2/real/robot_backend/wlrobot_o1/wlrobot_o1_backend.cpp
#include "sim2/real/robot_backend/wlrobot_o1/wlrobot_o1_backend.h"

WlrobotO1Backend::WlrobotO1Backend(std::shared_ptr<const BaseRobotConfig> cfg,
                                   const std::string& net_interface,
                                   const std::string& hands_type)
    : BaseRobotBackend(cfg, net_interface) {

}

void WlrobotO1Backend::initChannel() {
  BaseRobotBackend::initChannel();
  ChannelFactory::Instance()->Init(cfg_->domain_id); //, net_interface_.c_str()); // initialize DDS communication
  shutdownMotionService();
  BaseRobotBackend::initRobotIO();
  wlrobot_tools::init_cmd_hg(low_cmd_, mode_machine_, mode_pr_);  
}

void WlrobotO1Backend::shutdownMotionService() {
 
}

void WlrobotO1Backend::initHgChannels() {
  mode_pr_ = Mode::PR;
  mode_machine_ = 0;

  // create publisher
  lowcmd_publisher_ = std::make_unique<ChannelPublisher<LowCmd_>>(cfg_->lowcmd_topic);
  lowcmd_publisher_->InitChannel();
  
  // create subscriber
  lowstate_subscriber_ = std::make_unique<ChannelSubscriber<LowState_>>(cfg_->lowstate_topic);
  lowstate_subscriber_->InitChannel(
    [this](const void *message) {
      this->LowStateHgHandler(message);
    }, 1
  );
}

void WlrobotO1Backend::initWujiHandsCMDChannel() {
  leftHandcmd_publisher_ = std::make_unique<ChannelPublisher<HandCmd_>>(hand_cfg.left_cmd_topic);
  leftHandcmd_publisher_->InitChannel();

  rightHandcmd_publisher_ = std::make_unique<ChannelPublisher<HandCmd_>>(hand_cfg.right_cmd_topic);
  rightHandcmd_publisher_->InitChannel();
}

void WlrobotO1Backend::initRevo2HandsCMDChannel() {
  brainCoLeftHandcmd_publisher_ = std::make_unique<ChannelPublisher<BrainCoHandCmd_>>(hand_cfg.left_cmd_topic);
  brainCoLeftHandcmd_publisher_->InitChannel();

  brainCoRightHandcmd_publisher_ = std::make_unique<ChannelPublisher<BrainCoHandCmd_>>(hand_cfg.right_cmd_topic);
  brainCoRightHandcmd_publisher_->InitChannel();
}

void WlrobotO1Backend::LowStateHgHandler(const void *message) {
  const LowState_& msg = *(const LowState_ *)message;
  
  // update lowstate receive time
  BaseRobotBackend::updateLastMsgTime();

  // update mode machine
  if (mode_machine_ != msg.mode_machine()) { 
    if (mode_machine_ == 0) FRC_HIGHLIGHT("[WlrobotO1Backend.LowStateHgHandler] O1 mode_machine: " << unsigned(msg.mode_machine()));
    mode_machine_ = msg.mode_machine(); 
  }
  
  // update gamepad
  if (listenerPtr_) listenerPtr_->updateGamepadFromLowState(&msg.wireless_remote()[0], 40);
  
  CustomTypes::RobotBackendRawState raw_state;
  raw_state =  CustomTypes::RobotBackendRawState(jointDim_);
  raw_state.tick = msg.sequences();

  raw_state.root_quat << msg.imu_state().quaternion()[0],
                  msg.imu_state().quaternion()[1],
                  msg.imu_state().quaternion()[2],
                  msg.imu_state().quaternion()[3];

  raw_state.root_ang_vel << msg.imu_state().gyroscope()[0],
                msg.imu_state().gyroscope()[1],
                msg.imu_state().gyroscope()[2];

  for (int i = 0; i < jointDim_; ++i) {
    raw_state.joint_pos[i] = msg.motor_state()[i].q();
    raw_state.joint_vel[i] = msg.motor_state()[i].dq();
  }

  raw_state_buffer_.SetData(raw_state);
}

void WlrobotO1Backend::sendAction(const CustomTypes::RobotBackendAction& action) {
  for (size_t i = 0; i < jointDim_; ++i) {
    low_cmd_.motor_cmd().at(i).mode() = 0x02; 
    low_cmd_.motor_cmd().at(i).tau()  = action.torque[i];
    low_cmd_.motor_cmd().at(i).q()    = action.joint_pos[i];
    low_cmd_.motor_cmd().at(i).dq()   = action.joint_vel[i];
    low_cmd_.motor_cmd().at(i).kp()   = action.kp[i];
    low_cmd_.motor_cmd().at(i).kd()   = action.kd[i];
  }
  sendCmd(low_cmd_);
  // if (hands_type_ == "wuji") sendHandCmd(action.hands);
}

void WlrobotO1Backend::sendCmd(LowCmd_& cmd) {
  LowCmd_ dds_low_command{};
  dds_low_command.mode_pr()      = static_cast<uint8_t>(mode_pr_);
  dds_low_command.mode_machine() = mode_machine_;
  dds_low_command.sequences()    = 1;

  for (size_t i = 0; i < jointDim_; ++i) {
    dds_low_command.motor_cmd().at(i).mode() = 0x02;  
    dds_low_command.motor_cmd().at(i).tau()  = cmd.motor_cmd().at(i).tau();
    dds_low_command.motor_cmd().at(i).q()    = cmd.motor_cmd().at(i).q();
    dds_low_command.motor_cmd().at(i).dq()   = cmd.motor_cmd().at(i).dq();
    dds_low_command.motor_cmd().at(i).kp()   = cmd.motor_cmd().at(i).kp();
    dds_low_command.motor_cmd().at(i).kd()   = cmd.motor_cmd().at(i).kd();
  }
  lowcmd_publisher_->Write(dds_low_command);
}

void WlrobotO1Backend::sendHandCmd(const CustomTypes::RobotBackendHands& hands) {
  if (hands_type_ == "wuji") sendWujiHandCmd(hands);
  if (hands_type_ == "brainco_revo2") sendBrainCoHandCmd(hands);
}

void WlrobotO1Backend::sendWujiHandCmd(const CustomTypes::RobotBackendHands& hands) {
  BaseRobotBackend::parseHandsCMD(hands);

  for (int i = 0; i < handsDim_ / 2; ++i) {
    leftHand_cmd_.q().at(i)  = tools::clip(left_hand_pos_[i], wuji_minLimits_left[i], wuji_maxLimits_left[i]);
    rightHand_cmd_.q().at(i) = tools::clip(right_hand_pos_[i], wuji_minLimits_right[i], wuji_maxLimits_right[i]);
  }
  
  leftHandcmd_publisher_->Write(leftHand_cmd_);
  rightHandcmd_publisher_->Write(rightHand_cmd_);
}

void WlrobotO1Backend::sendBrainCoHandCmd(const CustomTypes::RobotBackendHands& hands) {
  BaseRobotBackend::parseHandsCMD(hands);

  for (int i = 0; i < handsDim_ / 2; ++i) {
    brainCoLeftHand_cmd_.q().at(i)  = tools::clip(left_hand_pos_[i], revo2_minLimits_left[i], revo2_maxLimits_left[i]);
    brainCoRightHand_cmd_.q().at(i) = tools::clip(right_hand_pos_[i], revo2_minLimits_right[i], revo2_maxLimits_right[i]);
  }
  
  brainCoLeftHandcmd_publisher_->Write(brainCoLeftHand_cmd_);
  brainCoRightHandcmd_publisher_->Write(brainCoRightHand_cmd_);
}

// for check real robot status
void WlrobotO1Backend::initHgLowstateChannels() {
  ChannelFactory::Instance()->Init(cfg_->domain_id); //, net_interface_.c_str()); // initialize DDS communications
  // create subscriber
  lowstate_subscriber_ = std::make_unique<ChannelSubscriber<LowState_>>(cfg_->lowstate_topic);
  lowstate_subscriber_->InitChannel(
    [this](const void *message) {
      this->LowStateHgHandler(message);
    }, 1
  );
}

// for simulate robot
void WlrobotO1Backend::initSimulateChannel() {
  ChannelFactory::Instance()->Init(cfg_->domain_id); //, net_interface_.c_str()); // initialize DDS communications
  raw_action_buffer_.SetData(CustomTypes::RobotBackendAction(jointDim_, handsDim_));
  lowstate_publisher_ = std::make_unique<ChannelPublisher<LowState_>>(cfg_->lowstate_topic);
  lowstate_publisher_->InitChannel();

  // create subscriber
  lowcmd_subscriber_ = std::make_unique<ChannelSubscriber<LowCmd_>>(cfg_->lowcmd_topic);
  lowcmd_subscriber_->InitChannel(
    [this](const void *message) {
      this->LowCmdHgHandler(message);
    }, 1
  );
}

void WlrobotO1Backend::LowCmdHgHandler(const void *message) {
  const LowCmd_& msg = *(const LowCmd_ *)message;
  
  CustomTypes::RobotBackendAction raw_action;
  raw_action = CustomTypes::RobotBackendAction(jointDim_, handsDim_);
  for (int i = 0; i < jointDim_; ++i) {
    raw_action.joint_pos[i] = msg.motor_cmd()[i].q();
    raw_action.joint_vel[i] = msg.motor_cmd()[i].dq();
    raw_action.kp[i]        = msg.motor_cmd()[i].kp();
    raw_action.kd[i]        = msg.motor_cmd()[i].kd();
    raw_action.torque[i]    = msg.motor_cmd()[i].tau();
  }

  raw_action_buffer_.SetData(raw_action);
}

void WlrobotO1Backend::publishLowstate(const CustomTypes::RobotBackendRawState& raw_state) {
  LowState_ dds_low_state{};
  dds_low_state.sequences() = raw_state.tick;

  dds_low_state.imu_state().rpy()[0] = raw_state.root_ang_vel[0];
  dds_low_state.imu_state().rpy()[1] = raw_state.root_ang_vel[1];
  dds_low_state.imu_state().rpy()[2] = raw_state.root_ang_vel[2];

  dds_low_state.imu_state().quaternion()[0] = raw_state.root_quat[0];
  dds_low_state.imu_state().quaternion()[1] = raw_state.root_quat[1];
  dds_low_state.imu_state().quaternion()[2] = raw_state.root_quat[2];
  dds_low_state.imu_state().quaternion()[3] = raw_state.root_quat[3];

  for (int i = 0; i < jointDim_; ++i) {
    dds_low_state.motor_state()[i].q()  = raw_state.joint_pos[i];
    dds_low_state.motor_state()[i].dq() = raw_state.joint_vel[i];
  }

  // dds_low_state.crc() = unitree_tools::Crc32Core((uint32_t *)&dds_low_state,(sizeof(dds_low_state) >> 2) - 1);
  lowstate_publisher_->Write(dds_low_state);
}

// hands related
void WlrobotO1Backend::initHandsChannel() {
  ChannelFactory::Instance()->Init(cfg_->domain_id); //, net_interface_.c_str()); // initialize DDS communications

  initHandsCMDChannel();
  initHandStateChannel();
}

void WlrobotO1Backend::initWujiStateChannel() {
  leftHandstate_subscriber_  = std::make_unique<ChannelSubscriber<HandState_>>(hand_cfg.left_state_topic);
  leftHandstate_subscriber_->InitChannel(
    [this](const void *message) {
      this->wujiLeftHandStateHandler(message);
    }, 1
  );
  
  rightHandstate_subscriber_ = std::make_unique<ChannelSubscriber<HandState_>>(hand_cfg.right_state_topic);
  rightHandstate_subscriber_->InitChannel(
    [this](const void *message) {
      this->wujiRightHandStateHandler(message);
    }, 1
  );
}

void WlrobotO1Backend::wujiLeftHandStateHandler(const void *message) {
  const HandState_& msg = *(const HandState_ *)message;
  for (int i = 0; i < left_hand_num_dof_; ++i) {
    raw_hand_state_.hand_pos[i] = msg.q().at(i);
  }
  raw_hands_state_buffer_.SetData(raw_hand_state_);
}

void WlrobotO1Backend::wujiRightHandStateHandler(const void *message) {
  const HandState_& msg = *(const HandState_ *)message;
  for (int i = 0; i < right_hand_num_dof_; ++i) {
    raw_hand_state_.hand_pos[i + left_hand_num_dof_] = msg.q().at(i);
  }
  raw_hands_state_buffer_.SetData(raw_hand_state_);
}

void WlrobotO1Backend::initRevo2StateChannel() {
  brainCoLeftHandstate_subscriber_  = std::make_unique<ChannelSubscriber<BrainCoHandState_>>(hand_cfg.left_state_topic);
  brainCoLeftHandstate_subscriber_->InitChannel(
    [this](const void *message) {
      this->revo2LeftHandStateHandler(message);
    }, 1
  );
  
  brainCoRightHandstate_subscriber_ = std::make_unique<ChannelSubscriber<BrainCoHandState_>>(hand_cfg.right_state_topic);
  brainCoRightHandstate_subscriber_->InitChannel(
    [this](const void *message) {
      this->revo2RightHandStateHandler(message);
    }, 1
  );
}

void WlrobotO1Backend::revo2LeftHandStateHandler(const void *message) {
  const BrainCoHandState_& msg = *(const BrainCoHandState_ *)message;
  for (int i = 0; i < left_hand_num_dof_; ++i) {
    raw_hand_state_.hand_pos[i] = msg.q().at(i);
  }
  raw_hands_state_buffer_.SetData(raw_hand_state_);
}

void WlrobotO1Backend::revo2RightHandStateHandler(const void *message) {
  const BrainCoHandState_& msg = *(const BrainCoHandState_ *)message;
  for (int i = 0; i < right_hand_num_dof_; ++i) {
    raw_hand_state_.hand_pos[i + left_hand_num_dof_] = msg.q().at(i);
  }
  raw_hands_state_buffer_.SetData(raw_hand_state_);
}
