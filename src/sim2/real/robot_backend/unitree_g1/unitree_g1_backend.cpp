// sim2/real/robot_backend/unitree_g1/unitree_g1_backend.cpp
#include "sim2/real/robot_backend/unitree_g1/unitree_g1_backend.h"

UnitreeG1Backend::UnitreeG1Backend(std::shared_ptr<const BaseRobotConfig> cfg,
                                   const std::string& net_interface,
                                   const std::string& hands_type)
    : BaseRobotBackend(cfg, net_interface, hands_type)
{
  last_msg_time_ns_.store(
    std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()
    ).count(),
    std::memory_order_relaxed
  );
}

void UnitreeG1Backend::initChannel()
{
  BaseRobotBackend::initChannel();
  DBG_INFO("[UnitreeG1Backend.initChannel] net_interface: " << net_interface_);
  ChannelFactory::Instance()->Init(cfg_->domain_id); //, net_interface_.c_str()); // initialize DDS communication
  shutdownMotionService();
  initRobotIO();
  unitree_tools::init_cmd_hg(low_cmd_, mode_machine_, mode_pr_);
}

void UnitreeG1Backend::shutdownMotionService(){
  // try to shutdown motion control-related service
  msc_ = std::make_shared<unitree::robot::b2::MotionSwitcherClient>();
  msc_->SetTimeout(5.0f);
  msc_->Init();
  std::string form, name;
  while (msc_->CheckMode(form, name), !name.empty()) {
    FRC_INFO("[UnitreeG1Backend.initChannel] predefine:try_deactivate_motion_service");
    if (msc_->ReleaseMode())
      FRC_INFO("[UnitreeG1Backend.initChannel] predefine:release_mode_failed");
    else
      FRC_INFO("[UnitreeG1Backend.initChannel] predefine:release_mode_success");
    sleep(5);
  }
}

void UnitreeG1Backend::initRobotIO(){
  if(cfg_->msg_type == "hg"){
    initHgChannels();
  } else {
    FRC_ERROR("[UnitreeG1Backend.initChannel] Invalid msg_type" << cfg_->msg_type);
    throw std::invalid_argument("Invalid msg_type: " + cfg_->msg_type);
  }

  if(hands_type_ == "dex3"){
   initDex3Hands();
  }
}

void UnitreeG1Backend::initHgChannels(){
  // g1 and h1_2 use the hg msg type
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

void UnitreeG1Backend::initDex3Hands(){
  leftHandcmd_publisher_ = std::make_unique<ChannelPublisher<HandCmd_>>(cfg_->hand_map.at(hands_type_).left_cmd_topic);
  leftHandcmd_publisher_->InitChannel();

  rightHandcmd_publisher_ = std::make_unique<ChannelPublisher<HandCmd_>>(cfg_->hand_map.at(hands_type_).right_cmd_topic);
  rightHandcmd_publisher_->InitChannel();

  leftHand_state_.motor_state().resize(MOTOR_MAX);
  leftHand_state_.press_sensor_state().resize(SENSOR_MAX);
  leftHand_cmd_.motor_cmd().resize(MOTOR_MAX);

  rightHand_state_.motor_state().resize(MOTOR_MAX);
  rightHand_state_.press_sensor_state().resize(SENSOR_MAX);
  rightHand_cmd_.motor_cmd().resize(MOTOR_MAX);
}

void UnitreeG1Backend::waitForLowState() {
  FRC_INFO("[UnitreeG1Backend.waitForLowState] predefine:waiting_connect_robot");
  while (raw_state_buffer_.GetCopy().tick == 0) {
    std::this_thread::sleep_for(std::chrono::duration<double>(control_dt_));
  }
  FRC_HIGHLIGHT("[UnitreeG1Backend.waitForLowState] predefine:connected_robot_success");
} 

void UnitreeG1Backend::LowStateHgHandler(const void *message) {
  const LowState_& msg = *(const LowState_ *)message;

  // CRC verify
  if (msg.crc() != unitree_tools::Crc32Core((uint32_t *)&msg, (sizeof(msg) >> 2) - 1)) {
    FRC_ERROR("[UnitreeG1Backend.LowStateHgHandler] CRC Error");
    std::exit(1);
    return;
  }
  
  // update lowstate receive time
  last_msg_time_ns_.store(
    std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()
    ).count(),
    std::memory_order_relaxed
  );

  // update mode machine
  if (mode_machine_ != msg.mode_machine()) { 
    if (mode_machine_ == 0) FRC_HIGHLIGHT("[UnitreeG1Backend.LowStateHgHandler] G1 mode_machine: " << unsigned(msg.mode_machine()));
    mode_machine_ = msg.mode_machine(); 
  }
  
  // update unitree gamepad
  if (listenerPtr_) {
    listenerPtr_->updateGamepadFromLowState(&msg.wireless_remote()[0], 40);
  }
  
  CustomTypes::RobotBackendRawState raw_state;
  raw_state =  CustomTypes::RobotBackendRawState(jointDim_);
  raw_state.tick = msg.tick();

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

bool UnitreeG1Backend::getRawState(CustomTypes::RobotBackendRawState& out){
  out = raw_state_buffer_.GetCopy();
  return true;
}

void UnitreeG1Backend::sendAction(const CustomTypes::RobotBackendAction& action) {
  for (size_t i = 0; i < jointDim_; ++i) {
    low_cmd_.motor_cmd().at(i).mode() = 1;  // 1:Enable, 0:Disable
    low_cmd_.motor_cmd().at(i).tau()  = action.torque[i];
    low_cmd_.motor_cmd().at(i).q()    = action.joint_pos[i];
    low_cmd_.motor_cmd().at(i).dq()   = action.joint_vel[i];
    low_cmd_.motor_cmd().at(i).kp()   = action.kp[i];
    low_cmd_.motor_cmd().at(i).kd()   = action.kd[i];
  }
  sendCmd(low_cmd_);

  //  set URDF Limits
  // const float maxLimits_left[7]=  {  1.05 ,  1.05  , 1.75 ,   0   ,  0    , 0     , 0   }; // set max motor value
  // const float minLimits_left[7]=  { -1.05 , -0.724 ,   0  , -1.57 , -1.75 , -1.57  ,-1.75}; 
  // const float maxLimits_right[7]= {  1.05 , 0.742  ,   0  ,  1.57 , 1.75  , 1.57  , 1.75}; 
  // const float minLimits_right[7]= { -1.05 , -1.05  , -1.75,    0  ,  0    ,   0   ,0    }; 
     
  if (hands_type_ == "dex3") {
    Eigen::VectorXf lefthand_pos  = action.hands.joint_pos.segment(0, 7);
    Eigen::VectorXf righthand_pos = action.hands.joint_pos.segment(7, 7);
    Eigen::VectorXf lefthand_vel  = action.hands.joint_vel.segment(0, 7);
    Eigen::VectorXf righthand_vel = action.hands.joint_vel.segment(7, 7);

    Eigen::VectorXf leftHandPGain  = action.hands.kp.segment(0, 7);
    Eigen::VectorXf rightHandPGain = action.hands.kp.segment(7, 7);
    Eigen::VectorXf leftHandDGain  = action.hands.kd.segment(0, 7);
    Eigen::VectorXf rightHandDGain = action.hands.kd.segment(7, 7);

    for (int i = 0; i < MOTOR_MAX; ++i) {
      // Left hand
      {
        RIS_Mode ris_mode(i, 0x01, 0);
        uint8_t motor_mode = ris_mode.modeToUint8();
        leftHand_cmd_.motor_cmd()[i].mode(motor_mode);
        leftHand_cmd_.motor_cmd()[i].q(lefthand_pos[i]);
        leftHand_cmd_.motor_cmd()[i].dq(lefthand_vel[i]);
        leftHand_cmd_.motor_cmd()[i].kp(leftHandPGain[i]);
        leftHand_cmd_.motor_cmd()[i].kd(leftHandDGain[i]);
        leftHand_cmd_.motor_cmd()[i].tau(0);
      }

      // Right hand
      {
        RIS_Mode ris_mode(i, 0x01, 0);
        uint8_t motor_mode = ris_mode.modeToUint8();
        rightHand_cmd_.motor_cmd()[i].mode(motor_mode);
        rightHand_cmd_.motor_cmd()[i].q(righthand_pos[i]);
        rightHand_cmd_.motor_cmd()[i].dq(righthand_vel[i]);
        rightHand_cmd_.motor_cmd()[i].kp(rightHandPGain[i]);
        rightHand_cmd_.motor_cmd()[i].kd(rightHandDGain[i]);
        rightHand_cmd_.motor_cmd()[i].tau(0);
      }
    }
    sendHandCmd(leftHand_cmd_, rightHand_cmd_);
  }
}

void UnitreeG1Backend::sendCmd(LowCmd_& cmd) {
  LowCmd_ dds_low_command{};
  dds_low_command.mode_pr()      = static_cast<uint8_t>(mode_pr_);
  dds_low_command.mode_machine() = mode_machine_;

  for (size_t i = 0; i < jointDim_; ++i) {
    dds_low_command.motor_cmd().at(i).mode() = 1;  // 1:Enable, 0:Disable
    dds_low_command.motor_cmd().at(i).tau()  = cmd.motor_cmd().at(i).tau();
    dds_low_command.motor_cmd().at(i).q()    = cmd.motor_cmd().at(i).q();
    dds_low_command.motor_cmd().at(i).dq()   = cmd.motor_cmd().at(i).dq();
    dds_low_command.motor_cmd().at(i).kp()   = cmd.motor_cmd().at(i).kp();
    dds_low_command.motor_cmd().at(i).kd()   = cmd.motor_cmd().at(i).kd();
  }

  dds_low_command.crc() = unitree_tools::Crc32Core((uint32_t *)&dds_low_command,(sizeof(dds_low_command) >> 2) - 1);
  lowcmd_publisher_->Write(dds_low_command);
}

void UnitreeG1Backend::sendHandCmd(HandCmd_& leftHand_cmd_, HandCmd_& rightHand_cmd_) {
  leftHandcmd_publisher_->Write(leftHand_cmd_);
  rightHandcmd_publisher_->Write(rightHand_cmd_);
}

bool UnitreeG1Backend::isConnected() const{
  auto last = last_msg_time_ns_.load(std::memory_order_relaxed);
  return checkTimeout(last, std::chrono::milliseconds(1000));
}

void UnitreeG1Backend::initHgLowstateChannels(){
  ChannelFactory::Instance()->Init(cfg_->domain_id); //, net_interface_.c_str()); // initialize DDS communications
  // create subscriber
  lowstate_subscriber_ = std::make_unique<ChannelSubscriber<LowState_>>(cfg_->lowstate_topic);
  lowstate_subscriber_->InitChannel(
    [this](const void *message) {
      this->LowStateHgHandler(message);
    }, 1
  );
}

void UnitreeG1Backend::initSimulateChannel(){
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

void UnitreeG1Backend::LowCmdHgHandler(const void *message) {
  const LowCmd_& msg = *(const LowCmd_ *)message;

  // CRC verify
  if (msg.crc() != unitree_tools::Crc32Core((uint32_t *)&msg, (sizeof(msg) >> 2) - 1)) {
    FRC_ERROR("[UnitreeG1Backend.LowCmdHgHandler] CRC Error");
    std::exit(1);
    return;
  }
  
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

bool UnitreeG1Backend::getRawAction(CustomTypes::RobotBackendAction& out){
  out = raw_action_buffer_.GetCopy();
  return true;
}

void UnitreeG1Backend::publishLowstate(const CustomTypes::RobotBackendRawState& raw_state) {
  LowState_ dds_low_state{};
  dds_low_state.tick() = raw_state.tick;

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

  dds_low_state.crc() = unitree_tools::Crc32Core((uint32_t *)&dds_low_state,(sizeof(dds_low_state) >> 2) - 1);
  lowstate_publisher_->Write(dds_low_state);
}