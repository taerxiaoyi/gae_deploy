// sim2/real/robot_backend/wlrobot_o1/wlrobot_o1_backend.cpp
#include "sim2/real/robot_backend/wlrobot_o1/wlrobot_o1_backend.h"

WlrobotO1Backend::WlrobotO1Backend(std::shared_ptr<const BaseRobotConfig> cfg,
                                   const std::string& net_interface,
                                   const std::string& hands_type)
    : BaseRobotBackend(cfg, net_interface) 
{
  if (cfg_->target_robot_state == "debug_mode") {
    target_robot_state_ = RobotState::DEBUG_MODE;
  } else if (cfg_->target_robot_state == "gae_mode") {
    target_robot_state_ = RobotState::GAE_MODE;
  }
}

void WlrobotO1Backend::initChannel() {
  BaseRobotBackend::initChannel();
  ChannelFactory::Instance()->Init(cfg_->domain_id); //, net_interface_.c_str()); // initialize DDS communication
  initRobotStateChannels();
  if (cfg_->enable_shutdown_motion_service) shutdownMotionService();
  BaseRobotBackend::checkMsgType();
  wlrobot_tools::init_cmd_hg(low_cmd_, mode_machine_, mode_pr_);  
}

void WlrobotO1Backend::initRobotStateChannels() {
  robot_state_subscriber_ = std::make_unique<ChannelSubscriber<Robotstate_>>(robot_cfg_.robot_state_topic);
  robot_state_subscriber_->InitChannel(
    [this](const void *message) {
      this->RobotStateHandler(message);
    }, 1
  );
}

void WlrobotO1Backend::RobotStateHandler(const void *message) {
  const Robotstate_& msg = *(const Robotstate_ *)message;
  const uint8_t state = static_cast<uint8_t>(msg.mode());
  current_robot_state_   = state;
  robot_state_received_  = true;
  RuntimeStatus::instance().setRobotState(static_cast<int>(state), wlrobot_tools::robotStateToString(static_cast<RobotState>(state)));
}

void WlrobotO1Backend::shutdownMotionService() {
  RuntimeStatus::instance().setPhase(RuntimePhase::SwitchingDebugMode); 
  robot_state_switch_publisher_ = std::make_unique<ChannelPublisher<RobotstateSwitch_>>(robot_cfg_.robot_state_switch_topic);
  robot_state_switch_publisher_->InitChannel();
  RobotstateSwitch_ robot_state_switch{};

  constexpr int kMaxRetry = 5;
  constexpr int kSleepSec = 2;

  int retry = 0;

  while (!robot_state_received_ && retry < kMaxRetry) {
    FRC_INFO("[WlrobotO1Backend.shutdownMotionService] Waiting to receive robot state...");
    sleep(kSleepSec);
    ++retry;
  }

  if (!robot_state_received_) {
    FRC_ERROR("[WlrobotO1Backend.shutdownMotionService] Failed to receive robot state.");
    std::exit(0);
  }

  retry = 0;
  while (current_robot_state_.load() == static_cast<uint8_t>(RobotState::INIT_MODE) && retry < kMaxRetry) {
    FRC_INFO("[WlrobotO1Backend.shutdownMotionService] Exiting initial mode, "
             << "current_state=" << static_cast<int>(current_robot_state_.load())
             << ", switch_mode=" << static_cast<int>(RobotState::DISABLE_MODE)
             << ", retry=" << retry + 1 << "/" << kMaxRetry);

    robot_state_switch.switch_mode(static_cast<uint8_t>(RobotState::DISABLE_MODE));
    robot_state_switch_publisher_->Write(robot_state_switch);
    sleep(kSleepSec);
    ++retry;
  }

  if (current_robot_state_.load() == static_cast<uint8_t>(RobotState::INIT_MODE)) {
    FRC_ERROR("[WlrobotO1Backend.shutdownMotionService] Failed to exit initial mode, "
              << "current_state=" << static_cast<int>(current_robot_state_.load()));
    std::exit(0);
  }

  retry = 0;
  while (current_robot_state_.load() != static_cast<uint8_t>(target_robot_state_) && retry < kMaxRetry) {
    FRC_INFO("[WlrobotO1Backend.shutdownMotionService] Trying to switch mode, "
             << "current_state=" << static_cast<int>(current_robot_state_.load())
             << ", switch_mode=" << static_cast<int>(target_robot_state_)
             << ", retry=" << retry + 1 << "/" << kMaxRetry);

    robot_state_switch.switch_mode(static_cast<uint8_t>(target_robot_state_));
    robot_state_switch_publisher_->Write(robot_state_switch);
    sleep(kSleepSec);
    ++retry;
  }

  if (current_robot_state_.load() != static_cast<uint8_t>(target_robot_state_)) {
    FRC_ERROR("[WlrobotO1Backend.shutdownMotionService] Failed to enter debug mode, " << "current_state=" << static_cast<int>(current_robot_state_.load()));
    std::exit(0);
  }

  FRC_INFO("[WlrobotO1Backend.shutdownMotionService] Debug mode switched successfully, " << "current_state=" << static_cast<int>(current_robot_state_.load()));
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
                  
  raw_state.root_lin_acc << msg.imu_state().accelerometer()[0],
                  msg.imu_state().accelerometer()[1],
                  msg.imu_state().accelerometer()[2];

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

  initRobotStateChannels();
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

  // create robotstate publisher
  robot_state_publisher_ = std::make_unique<ChannelPublisher<Robotstate_>>(robot_cfg_.robot_state_topic);
  robot_state_publisher_->InitChannel();
}

void WlrobotO1Backend::LowCmdHgHandler(const void *message) {
  const LowCmd_& msg = *(const LowCmd_ *)message;
  
  // update cmd receive time
  BaseRobotBackend::updateLastCmdTime();
  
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
  dds_low_state.wireless_remote() = raw_state.wireless_remote;

  dds_low_state.imu_state().gyroscope()[0] = raw_state.root_ang_vel[0];
  dds_low_state.imu_state().gyroscope()[1] = raw_state.root_ang_vel[1];
  dds_low_state.imu_state().gyroscope()[2] = raw_state.root_ang_vel[2];

  dds_low_state.imu_state().quaternion()[0] = raw_state.root_quat[0];
  dds_low_state.imu_state().quaternion()[1] = raw_state.root_quat[1];
  dds_low_state.imu_state().quaternion()[2] = raw_state.root_quat[2];
  dds_low_state.imu_state().quaternion()[3] = raw_state.root_quat[3];

  dds_low_state.imu_state().accelerometer()[0] = raw_state.root_lin_acc[0];
  dds_low_state.imu_state().accelerometer()[1] = raw_state.root_lin_acc[1];
  dds_low_state.imu_state().accelerometer()[2] = raw_state.root_lin_acc[2];

  for (int i = 0; i < jointDim_; ++i) {
    dds_low_state.motor_state()[i].q()  = raw_state.joint_pos[i];
    dds_low_state.motor_state()[i].dq() = raw_state.joint_vel[i];
  }

  // dds_low_state.crc() = unitree_tools::Crc32Core((uint32_t *)&dds_low_state,(sizeof(dds_low_state) >> 2) - 1);
  lowstate_publisher_->Write(dds_low_state);
  // o1 simulate send robot state
  publishRobotstate();
}

void WlrobotO1Backend::publishRobotstate() {
  Robotstate_ dds_robot_state{};
  dds_robot_state.mode() = static_cast<uint8_t>(target_robot_state_);
  robot_state_publisher_->Write(dds_robot_state);
}

bool WlrobotO1Backend::isGAEMode() {
  // only relsove gae switch to locomotion case
  if (cfg_->target_robot_state == "gae_mode") {
    if (current_robot_state_.load() == static_cast<uint8_t>(RobotState::GAE_MODE)){
      return true;
    } else {
      return false;
    }
  }

  return true;
}

