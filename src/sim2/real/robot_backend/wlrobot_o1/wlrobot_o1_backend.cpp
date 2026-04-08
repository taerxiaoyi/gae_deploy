// sim2/real/robot_backend/wlrobot_o1/wlrobot_o1_backend.cpp
#include "sim2/real/robot_backend/wlrobot_o1/wlrobot_o1_backend.h"

WlrobotO1Backend::WlrobotO1Backend(std::shared_ptr<const BaseRobotConfig> cfg,
                                   const std::string& net_interface,
                                   const std::string& hands_type)
    : BaseRobotBackend(cfg, net_interface)
{

}

void WlrobotO1Backend::initChannel()
{
  BaseRobotBackend::initChannel();
  DBG_INFO("[WlrobotO1Backend.initChannel] net_interface: " << net_interface_);
  ChannelFactory::Instance()->Init(cfg_->domain_id); //, net_interface_.c_str()); // initialize DDS communication
  shutdownMotionService();
  initRobotIO();
  wlrobot_tools::init_cmd_hg(low_cmd_, mode_machine_, mode_pr_);  
}

void WlrobotO1Backend::shutdownMotionService(){
 
}

void WlrobotO1Backend::initRobotIO(){
  if(cfg_->msg_type == "hg"){
    initHgChannels();
  } else {
    FRC_ERROR("[WlrobotO1Backend.initChannel] Invalid msg_type" << cfg_->msg_type);
    throw std::invalid_argument("Invalid msg_type: " + cfg_->msg_type);
  }

  if(cfg_->hands_type == "wuji"){
    initWujiHands();
  }
}

void WlrobotO1Backend::initHgChannels(){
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

void WlrobotO1Backend::initWujiHands(){
  const auto& hand_cfg = cfg_->getHandsConfig(cfg_->hands_type);
  leftHandcmd_publisher_ = std::make_unique<ChannelPublisher<HandCmd_>>(hand_cfg.left_cmd_topic);
  leftHandcmd_publisher_->InitChannel();

  rightHandcmd_publisher_ = std::make_unique<ChannelPublisher<HandCmd_>>(hand_cfg.right_cmd_topic);
  rightHandcmd_publisher_->InitChannel();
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
  if (listenerPtr_) {
    listenerPtr_->updateGamepadFromLowState(&msg.wireless_remote()[0], 40);
  }
  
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
  // if (cfg_->hands_type == "wuji") sendHandCmd(action.hands);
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
  const auto& hand_cfg = cfg_->getHandsConfig(cfg_->hands_type);
  Eigen::VectorXf lefthand_pos  = hands.joint_pos.segment(0, hand_cfg.left_hand_num_dof);
  Eigen::VectorXf righthand_pos = hands.joint_pos.segment(hand_cfg.left_hand_num_dof, hand_cfg.right_hand_num_dof);
  Eigen::VectorXf lefthand_vel  = hands.joint_vel.segment(0, hand_cfg.left_hand_num_dof);
  Eigen::VectorXf righthand_vel = hands.joint_vel.segment(hand_cfg.left_hand_num_dof, hand_cfg.right_hand_num_dof);

  Eigen::VectorXf leftHandPGain  = hands.kp.segment(0, hand_cfg.left_hand_num_dof);
  Eigen::VectorXf rightHandPGain = hands.kp.segment(hand_cfg.left_hand_num_dof, hand_cfg.right_hand_num_dof);
  Eigen::VectorXf leftHandDGain  = hands.kd.segment(0, hand_cfg.left_hand_num_dof);
  Eigen::VectorXf rightHandDGain = hands.kd.segment(hand_cfg.left_hand_num_dof, hand_cfg.right_hand_num_dof);

  for (int i = 0; i < MOTOR_MAX; ++i) {
    leftHand_cmd_.q().at(i)  = tools::clip(lefthand_pos[i], minLimits_left[i], maxLimits_left[i]);
    rightHand_cmd_.q().at(i) = tools::clip(righthand_pos[i], minLimits_right[i], maxLimits_right[i]);
  }
  leftHandcmd_publisher_->Write(leftHand_cmd_);
  rightHandcmd_publisher_->Write(rightHand_cmd_);
}

// for check real robot status
void WlrobotO1Backend::initHgLowstateChannels(){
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
void WlrobotO1Backend::initSimulateChannel(){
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
void WlrobotO1Backend::initHandsChannel(){
  ChannelFactory::Instance()->Init(cfg_->domain_id); //, net_interface_.c_str()); // initialize DDS communications
  if(cfg_->hands_type == "wuji"){
    initHandStateChannels();
    initWujiHands();
  }
}

void WlrobotO1Backend::initHandStateChannels(){
  raw_hand_state_ = CustomTypes::RobotBackendRawHandState(handsDim_);
  raw_hands_state_buffer_.SetData(raw_hand_state_);
  
  leftHandstate_subscriber_  = std::make_unique<ChannelSubscriber<HandState_>>(cfg_->getHandsConfig(cfg_->hands_type).left_state_topic);
  leftHandstate_subscriber_->InitChannel(
    [this](const void *message) {
      this->leftHandStateHandler(message);
    }, 1
  );
  
  rightHandstate_subscriber_ = std::make_unique<ChannelSubscriber<HandState_>>(cfg_->getHandsConfig(cfg_->hands_type).right_state_topic);
  rightHandstate_subscriber_->InitChannel(
    [this](const void *message) {
      this->rightHandStateHandler(message);
    }, 1
  );
}

void WlrobotO1Backend::leftHandStateHandler(const void *message) {
  const HandState_& msg = *(const HandState_ *)message;
  for (int i = 0; i < cfg_->getHandsConfig(cfg_->hands_type).left_hand_num_dof; ++i) {
    raw_hand_state_.hand_pos[i] = msg.q().at(i);
  }
  raw_hands_state_buffer_.SetData(raw_hand_state_);
}

void WlrobotO1Backend::rightHandStateHandler(const void *message) {
  const HandState_& msg = *(const HandState_ *)message;
  for (int i = 0; i < cfg_->getHandsConfig(cfg_->hands_type).right_hand_num_dof; ++i) {
    raw_hand_state_.hand_pos[i + cfg_->getHandsConfig(cfg_->hands_type).left_hand_num_dof] = msg.q().at(i);
  }
  raw_hands_state_buffer_.SetData(raw_hand_state_);
}

void WlrobotO1Backend::getAllHandLimits(const float*& min_left, const float*& max_left, const float*& min_right, const float*& max_right) const {
  min_left  = minLimits_left;
  max_left  = maxLimits_left;
  min_right = minLimits_right;
  max_right = maxLimits_right;
}