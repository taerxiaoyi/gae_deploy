// sim2/real/robot_backend/sber_green/sber_green_backend.cpp
#include "sim2/real/robot_backend/sber_green/sber_green_backend.h"

SberGreenBackend::SberGreenBackend(std::shared_ptr<const BaseRobotConfig> cfg)
    : BaseRobotBackend(cfg)
{

}

void SberGreenBackend::initChannel()
{
  BaseRobotBackend::initChannel();
  ChannelFactory::Instance()->Init(cfg_->domain_id); //, net_interface_.c_str()); // initialize DDS communication
  shutdownMotionService();
  BaseRobotBackend::checkMsgType();
  green_tools::init_cmd_hg(low_cmd_, mode_machine_);

  low_state_.actuators_state().resize(35);
}

void SberGreenBackend::initHgChannels(){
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

void SberGreenBackend::LowStateHgHandler(const void *message) {
  const LowState_& msg = *(const LowState_ *)message;
  
  // update lowstate receive time
  BaseRobotBackend::updateLastMsgTime();

  // update mode machine
  // if (mode_machine_ != msg.state()) {
  //   if (mode_machine_ == 0) FRC_HIGHLIGHT("[SberGreenBackend.LowStateHgHandler] Green state: "<< unsigned(msg.state()));
  //   mode_machine_ = msg.state();
  // }
  
  // update gamepad
  // if (listenerPtr_) listenerPtr_->updateGamepadFromLowState(&msg.wireless_remote()[0], 40);
  
  CustomTypes::RobotBackendRawState raw_state;
  raw_state = CustomTypes::RobotBackendRawState(jointDim_);
  raw_state.tick = 1;

  raw_state.root_quat << msg.imu().quaternion()[0],
                  msg.imu().quaternion()[1],
                  msg.imu().quaternion()[2],
                  msg.imu().quaternion()[3];

  raw_state.root_lin_acc << msg.imu().accel()[0],
                  msg.imu().accel()[1],
                  msg.imu().accel()[2];
                  
  raw_state.root_ang_vel << msg.imu().gyro()[0],
                  msg.imu().gyro()[1],
                  msg.imu().gyro()[2];
                
  for (int i = 0; i < jointDim_; ++i) {
    raw_state.joint_pos[i] = msg.actuators_state()[i].position();
    raw_state.joint_vel[i] = msg.actuators_state()[i].velocity();
  }

  raw_state_buffer_.SetData(raw_state);
}

void SberGreenBackend::sendAction(const CustomTypes::RobotBackendAction& action) {
  for (size_t i = 0; i < jointDim_; ++i) {
    auto& motor_cmd = low_cmd_.cmd()[i];

    motor_cmd.torque()   = action.torque[i];
    motor_cmd.position() = action.joint_pos[i];
    motor_cmd.velocity() = action.joint_vel[i];
    motor_cmd.kp()       = action.kp[i];
    motor_cmd.kd()       = action.kd[i];
  }

  // slots past the robot's joint count still carray the gains rather than zero
  for (size_t i = jointDim_; i < COMMAND_SLOTS; ++i) {
    auto& motor_cmd = low_cmd_.cmd()[i];

    motor_cmd.kp() = DEFAULT_KP;
    motor_cmd.kd() = DEFAULT_KD;
  }

  sendCmd(low_cmd_);
}

void SberGreenBackend::sendCmd(LowCmd_& cmd) {
  const auto ns   = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
  auto& stamp     = cmd.header().stamp();
  stamp.sec()     = static_cast<int32_t>(ns / 1000000000LL);
  stamp.nanosec() = static_cast<uint32_t>(ns % 1000000000LL);

  cmd.mode() = 0;
  lowcmd_publisher_->Write(cmd);
}

// for check real robot status
void SberGreenBackend::initHgLowstateChannels(){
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
void SberGreenBackend::initSimulateChannel(){
  ChannelFactory::Instance()->Init(cfg_->domain_id); //, net_interface_.c_str()); // initialize DDS communications
  raw_action_buffer_.SetData(CustomTypes::RobotBackendAction(jointDim_, handsDim_));
  low_state_.actuators_state().resize(35);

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

void SberGreenBackend::LowCmdHgHandler(const void *message) {
  const LowCmd_& msg = *(const LowCmd_ *)message;

  // update cmd receive time
  BaseRobotBackend::updateLastCmdTime();
  
  CustomTypes::RobotBackendAction raw_action;
  raw_action = CustomTypes::RobotBackendAction(jointDim_, handsDim_);

  for (int i = 0; i < jointDim_; ++i) {
    auto& motor_cmd = msg.cmd()[i];

    raw_action.joint_pos[i] = motor_cmd.position();
    raw_action.joint_vel[i] = motor_cmd.velocity();
    raw_action.kp[i]        = motor_cmd.kp();
    raw_action.kd[i]        = motor_cmd.kd();
    raw_action.torque[i]    = motor_cmd.torque();
  }

  raw_action_buffer_.SetData(raw_action);
}

void SberGreenBackend::publishLowstate(const CustomTypes::RobotBackendRawState& raw_state) {
  low_state_.imu().gyro()[0] = raw_state.root_ang_vel[0];
  low_state_.imu().gyro()[1] = raw_state.root_ang_vel[1];
  low_state_.imu().gyro()[2] = raw_state.root_ang_vel[2];

  low_state_.imu().quaternion()[0] = raw_state.root_quat[0];
  low_state_.imu().quaternion()[1] = raw_state.root_quat[1];
  low_state_.imu().quaternion()[2] = raw_state.root_quat[2];
  low_state_.imu().quaternion()[3] = raw_state.root_quat[3];

  low_state_.imu().accel()[0] = raw_state.root_lin_acc[0];
  low_state_.imu().accel()[1] = raw_state.root_lin_acc[1];
  low_state_.imu().accel()[2] = raw_state.root_lin_acc[2];

  for (int i = 0; i < jointDim_; ++i) {
    low_state_.actuators_state()[i].position() = raw_state.joint_pos[i];
    low_state_.actuators_state()[i].velocity() = raw_state.joint_vel[i];
  }

  low_state_.state() = 1;

  lowstate_publisher_->Write(low_state_);
}

