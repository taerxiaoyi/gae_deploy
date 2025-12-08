// sim2/simulator/G1Sim2RealEnv.cpp
#include <thread>
#include "utility/logger.h"
#include "utility/timer.h"
#include "sim2/real/g1_sim2real_env.h"

G1Sim2RealEnv::G1Sim2RealEnv(const std::string& net_interface,
                             std::shared_ptr<const BaseRobotConfig> cfg,
                             const std::string& hands_type,
                             std::shared_ptr<StateMachine> state_machine)
    : BaseEnv(cfg, hands_type, state_machine),
      net_interface_(net_interface)
{  
  initWorld();
  waitForLowState();  // wait for the subscriber to receive robot state
  unitree_tools::init_cmd_hg(low_cmd_, mode_machine_, mode_pr_);   // Initialize the command msg
  DBG_INFO("[G1Sim2RealEnv.Const] G1Sim2RealEnv Ready.");
}

void G1Sim2RealEnv::initWorld() {
  BaseEnv::initWorld();
  
  DBG_INFO("[G1Sim2RealEnv.initWorld] net_interface: " << net_interface_);
  ChannelFactory::Instance()->Init(cfg_->domain_id); //, net_interface_.c_str()); // initialize DDS communication

  // try to shutdown motion control-related service
  msc_ = std::make_shared<unitree::robot::b2::MotionSwitcherClient>();
  msc_->SetTimeout(5.0f);
  msc_->Init();
  std::string form, name;
  while (msc_->CheckMode(form, name), !name.empty()) {
    FRC_INFO("[G1Sim2RealEnv.initWorld] Try to deactivate the motion control-related service.");
    if (msc_->ReleaseMode())
      FRC_INFO("[G1Sim2RealEnv.initWorld] Failed to switch to Release Mode.");
    else
      FRC_INFO("[G1Sim2RealEnv.initWorld] ReleaseMode succeeded.");
    sleep(5);
  }

  // add robot state and action pub / sub
  if(cfg_->msg_type == "hg"){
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
  } else {
    FRC_ERROR("[G1Sim2RealEnv.Const] Invalid msg_type" << cfg_->msg_type);
    throw std::invalid_argument("Invalid msg_type: " + cfg_->msg_type);
  }
  
  // add left and right hands publisher
  if(hands_type_ == "dex3"){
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

  // create keypoints visualization publisher
  custom::ChannelFactory::Instance()->Init(cfg_->mocap_domain_id); 
  keypoints_publisher_ = std::make_unique<custom::ChannelPublisher<mujoco_visualization_KeypointsMsg>>(cfg_->mujoco_keypoints_topic, &mujoco_visualization_KeypointsMsg_desc);
  keypoints_publisher_->InitChannel();
}

void G1Sim2RealEnv::waitForLowState() {
  FRC_INFO("[G1Sim2RealEnv.waitForLowState] predefine:waiting_connect_robot");
  while (low_state_buffer_.GetCopy().tick() == 0) {
      std::this_thread::sleep_for(std::chrono::duration<double>(control_dt_));
  }
  FRC_HIGHLIGHT("[G1Sim2RealEnv.waitForLowState] predefine:connected_robot_success");
}

void G1Sim2RealEnv::LowStateHgHandler(const void *message) {
  const LowState_& msg = *(const LowState_ *)message;

  // CRC verify
  if (msg.crc() != unitree_tools::Crc32Core((uint32_t *)&msg, (sizeof(LowState_) >> 2) - 1)) {
    FRC_ERROR("[G1Sim2RealEnv.LowStateHgHandler] CRC Error");
    std::exit(1);
    return;
  }
  
  // update lowstate receive time
  last_msg_time_ = std::chrono::steady_clock::now();

  // update mode machine
  if (mode_machine_ != msg.mode_machine()) { 
    if (mode_machine_ == 0) FRC_HIGHLIGHT("[G1Sim2RealEnv.LowStateHgHandler] G1 mode_machine: " << unsigned(msg.mode_machine()));
    mode_machine_ = msg.mode_machine(); 
  }
  
  // update unitree gamepad
  if (listenerPtr_) {
    listenerPtr_->updateGamepadFromLowState(&msg.wireless_remote()[0], 40);
  }
  
  low_state_buffer_.SetData(msg);
  updateRobotState();
}

void G1Sim2RealEnv::updateRobotState() {
  LowState_ state = low_state_buffer_.GetCopy();

  // === get (generalized coordinates) ===
  Eigen::Vector3f rootPos = Eigen::Vector3f::Zero();  // currently set 0
  Eigen::Vector4f rootQuat;  
  rootQuat << state.imu_state().quaternion()[0],
              state.imu_state().quaternion()[1],
              state.imu_state().quaternion()[2],
              state.imu_state().quaternion()[3];
  Eigen::VectorXf jointPos(jointDim_);
  for (int i = 0; i < jointDim_; ++i) {
    jointPos[i] = state.motor_state()[i].q();
  }

  // === get velocity ===
  Eigen::Vector3f rootVel = Eigen::Vector3f::Zero();  // currently set 0
  Eigen::Vector3f rootAngVel;
  rootAngVel << state.imu_state().gyroscope()[0],
                state.imu_state().gyroscope()[1],
                state.imu_state().gyroscope()[2];
  Eigen::VectorXf jointVel(jointDim_);
  for (int i = 0; i < jointDim_; ++i) {
    jointVel[i] = state.motor_state()[i].dq();
  }

  // === Insert Root Pose ===
  gc_.segment(0, 3) = rootPos;
  gc_.segment(3, 4) = rootQuat;
  // === Insert Root Velocity ===
  gv_.segment(0, 3) = rootVel;
  gv_.segment(3, 3) = rootAngVel;
  // === Hands State 0 ===
  Eigen::VectorXf handsJointPos = Eigen::VectorXf::Zero(handsDim_);
  Eigen::VectorXf handsJointVel = Eigen::VectorXf::Zero(handsDim_);

  // 构造 full_position 和 full_velocity（joint + hands）
  Eigen::VectorXf full_position = tools::concatJointAndHand(jointPos, handsJointPos, jointDim_, handsDim_);
  Eigen::VectorXf full_velocity = tools::concatJointAndHand(jointVel, handsJointVel, jointDim_, handsDim_);

  if (handsDim_ > 0) { // 如果需要兼容手的 reordering
    gc_.tail(actuatorDim_) = tools::resolveCompatibilityConcat(full_position, cfg_->hand_map.at(hands_type_).joint_concat_index);
    gv_.tail(actuatorDim_) = tools::resolveCompatibilityConcat(full_velocity, cfg_->hand_map.at(hands_type_).joint_concat_index);
  } else {
    gc_.tail(actuatorDim_) = full_position;
    gv_.tail(actuatorDim_) = full_velocity;
  }

  // === 更新 robotStatus 共享结构 ===
  if (robotStatusBufferPtr_) {
    robotStatus status;
    memcpy(status.data.position, gc_.data(), gcDim_ * sizeof(float));
    memcpy(status.data.velocity, gv_.data(), gvDim_ * sizeof(float));
    status.data.timestamp = state.tick();  
    robotStatusBufferPtr_->SetData(status);
  }
}

void G1Sim2RealEnv::sendCmd(LowCmd_& cmd) {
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

void G1Sim2RealEnv::sendHandCmd(HandCmd_& leftHand_cmd_, HandCmd_& rightHand_cmd_) {
  leftHandcmd_publisher_->Write(leftHand_cmd_);
  rightHandcmd_publisher_->Write(rightHand_cmd_);
}

void G1Sim2RealEnv::zeroTorqueState() {
  FRC_INFO("[G1Sim2RealEnv.zeroTorqueState] predefine:enter_zero_torque");
  FRC_HIGHLIGHT("[G1Sim2RealEnv.zeroTorqueState] predefine:waiting_start_signal");
  Timer zeroTorqueStateTimer(control_dt_);

  while (listenerPtr_ && listenerPtr_->gamepad_.start.pressed != 1) {
    unitree_tools::create_zero_cmd(low_cmd_);  
    sendCmd(low_cmd_);
    zeroTorqueStateTimer.wait();
  }
  FRC_HIGHLIGHT("[G1Sim2RealEnv.zeroTorqueState] predefine:start_signal_received");
}

void G1Sim2RealEnv::moveToDefaultPos() {
  FRC_INFO("[G1Sim2RealEnv.moveToDefaultPos] predefine:moving_default_position");
  Timer moveToDefaultPosTimer(control_dt_);

  const float total_time = 2.0f;
  int num_step = static_cast<int>(total_time / control_dt_);

  // config 参数
  const auto& default_joint_pos = cfg_->default_angles;
  int dof_size = jointDim_;

  // 初始位置
  std::vector<float> init_dof_pos(dof_size, 0.0f);
  LowState_ state = low_state_buffer_.GetCopy();
  for (int i = 0; i < dof_size; ++i) {
      init_dof_pos[i] = state.motor_state()[i].q();
  }

  // move to default pos
  for (int i = 0; i < num_step; ++i) {
    float alpha = static_cast<float>(i) / num_step;
    for (int j = 0; j < dof_size; ++j) {
        int motor_idx = j;
        float target_q = init_dof_pos[motor_idx] * (1.0f - alpha) + default_joint_pos[motor_idx] * alpha;
        low_cmd_.motor_cmd()[motor_idx].q() = target_q;
        low_cmd_.motor_cmd()[motor_idx].dq() = 0;
        low_cmd_.motor_cmd()[motor_idx].kp() = jointPGain[motor_idx];
        low_cmd_.motor_cmd()[motor_idx].kd() = jointDGain[motor_idx];
        low_cmd_.motor_cmd()[motor_idx].tau() = 0;
    }
    sendCmd(low_cmd_);
    moveToDefaultPosTimer.wait();
  }

  if (hands_type_ == "dex3") {
    for (int i = 0; i < MOTOR_MAX; ++i) {
      // Left hand
      {
        RIS_Mode ris_mode(i, 0x01, 0);
        uint8_t motor_mode = ris_mode.modeToUint8();
        leftHand_cmd_.motor_cmd()[i].mode(motor_mode);
        leftHand_cmd_.motor_cmd()[i].q(0);
        leftHand_cmd_.motor_cmd()[i].dq(0);
        leftHand_cmd_.motor_cmd()[i].kp(leftHandPGain[i]);
        leftHand_cmd_.motor_cmd()[i].kd(leftHandDGain[i]);
        leftHand_cmd_.motor_cmd()[i].tau(0);
      }

      // Right hand
      {
        RIS_Mode ris_mode(i, 0x01, 0);
        uint8_t motor_mode = ris_mode.modeToUint8();
        rightHand_cmd_.motor_cmd()[i].mode(motor_mode);
        rightHand_cmd_.motor_cmd()[i].q(0);
        rightHand_cmd_.motor_cmd()[i].dq(0);
        rightHand_cmd_.motor_cmd()[i].kp(rightHandPGain[i]);
        rightHand_cmd_.motor_cmd()[i].kd(rightHandDGain[i]);
        rightHand_cmd_.motor_cmd()[i].tau(0);
      }
    }
    sendHandCmd(leftHand_cmd_, rightHand_cmd_);
  }

  FRC_INFO("[G1Sim2RealEnv.moveToDefaultPos] predefine:reached_default_position");
}

void G1Sim2RealEnv::defaultPosState() {
  DBG_INFO("[G1Sim2RealEnv.defaultPosState] Enter default pos state and perform warming up");
  FRC_HIGHLIGHT("[G1Sim2RealEnv.defaultPosState] predefine:waiting_btutton_a");

  Timer defaultPosStateTimer(control_dt_);

  // config 参数
  const auto& default_joint_pos = cfg_->default_angles;
  int dof_size = jointDim_;

  while (listenerPtr_ && listenerPtr_->gamepad_.A.pressed != 1) {
    for (int i = 0; i < dof_size; ++i) {
      int motor_idx = i;
      low_cmd_.motor_cmd()[motor_idx].q() = default_joint_pos[motor_idx];
      low_cmd_.motor_cmd()[motor_idx].dq() = 0;
      low_cmd_.motor_cmd()[motor_idx].kp() = jointPGain[motor_idx];
      low_cmd_.motor_cmd()[motor_idx].kd() = jointDGain[motor_idx];
      low_cmd_.motor_cmd()[motor_idx].tau() = 0;
    }
    sendCmd(low_cmd_);
    warmUpOnce();
    defaultPosStateTimer.wait();
  }
  FRC_HIGHLIGHT("[G1Sim2RealEnv.defaultPosState] predefine:button_a_received");
}

bool G1Sim2RealEnv::isRunning() const {
  // 1. 手柄急停
  if (listenerPtr_ && listenerPtr_->gamepad_.select.pressed == 1) {
      FRC_INFO("[G1Sim2RealEnv.isRunning] Emergency Stop!");
      FRC_INFO("[G1Sim2RealEnv.isRunning] Emergency Stop! at " << run_count << " count");
      return false;
  }

  // 2. 机器人掉线 watchdog
  auto now = std::chrono::steady_clock::now();
  auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_msg_time_).count();

  if (elapsed > 1000) { // 超过 1 秒没消息 → 判定掉线
      FRC_ERROR("[G1Sim2RealEnv.isRunning] predefine:robot_disconnected_lowstate_timeout");
      return false;
  }

  return running_;
}

void G1Sim2RealEnv::applyAction(const jointCMD& cmd) {
  // resolveCompatibilitySplit
  Eigen::VectorXf position_vec = Eigen::Map<const Eigen::VectorXf>(cmd.data.position, actuatorDim_);
  auto [joint_pos, hands_joint_pos] = tools::resolveCompatibilitySplit(position_vec, cfg_->hand_map.at(hands_type_).joint_split_index);

  Eigen::VectorXf vel_vec = Eigen::Map<const Eigen::VectorXf>(cmd.data.velocity, actuatorDim_);
  auto [joint_vel, hands_joint_vel] = tools::resolveCompatibilitySplit(vel_vec, cfg_->hand_map.at(hands_type_).joint_split_index);

  // 静态变量：只在第一次初始化
  static bool in_blending = true;
  static auto blend_start = std::chrono::steady_clock::now();
  static double blend_duration = 0.2; // s

  // check if in blending phrase
  if (in_blending) {
    double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - blend_start).count();
    double alpha = std::min(1.0, elapsed / blend_duration);

    const auto& default_joint_pos = cfg_->default_angles;

    for (int i = 0; i < jointDim_; ++i) {
      float blend_q   = (1 - alpha) * default_joint_pos[i] + alpha * joint_pos[i];
      float blend_dq  = (1 - alpha) * 0.0f + alpha * joint_vel[i];

      low_cmd_.motor_cmd()[i].q()   = blend_q;
      low_cmd_.motor_cmd()[i].dq()  = blend_dq;
      low_cmd_.motor_cmd()[i].kp()  = jointPGain[i];
      low_cmd_.motor_cmd()[i].kd()  = jointDGain[i];
      low_cmd_.motor_cmd()[i].tau() = 0.0f;
    }

    if (alpha >= 1.0) {
      in_blending = false;
      DBG_INFO("[G1Sim2RealEnv.applyAction] Blending finished, policy fully in control.");
    }
  }
  else {
    // blending over
    for (int i = 0; i < jointDim_; ++i) {
      low_cmd_.motor_cmd()[i].q()   = joint_pos[i];
      low_cmd_.motor_cmd()[i].dq()  = joint_vel[i];
      low_cmd_.motor_cmd()[i].kp()  = jointPGain[i];
      low_cmd_.motor_cmd()[i].kd()  = jointDGain[i];
      low_cmd_.motor_cmd()[i].tau() = 0.0f;
    }
  }
  sendCmd(low_cmd_);

  // set URDF Limits
  // const float maxLimits_left[7]=  {  1.05 ,  1.05  , 1.75 ,   0   ,  0    , 0     , 0   }; // set max motor value
  // const float minLimits_left[7]=  { -1.05 , -0.724 ,   0  , -1.57 , -1.75 , -1.57  ,-1.75}; 
  // const float maxLimits_right[7]= {  1.05 , 0.742  ,   0  ,  1.57 , 1.75  , 1.57  , 1.75}; 
  // const float minLimits_right[7]= { -1.05 , -1.05  , -1.75,    0  ,  0    ,   0   ,0    }; 

  if (hands_type_ == "dex3") {
    Eigen::VectorXf lefthand_pos  = hands_joint_pos.segment(0, 7);
    Eigen::VectorXf righthand_pos = hands_joint_pos.segment(7, 7);
    Eigen::VectorXf lefthand_vel  = hands_joint_vel.segment(0, 7);
    Eigen::VectorXf righthand_vel = hands_joint_vel.segment(7, 7);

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

  // 获取可视化数据
  Eigen::VectorXf visualization = state_machine_->getTaskVisualization();
  if (visualization.size() == 90) {
    Eigen::Map<Eigen::VectorXf>(keypoints_msg_.keypoints, 90) = visualization;
    keypoints_publisher_->Write(keypoints_msg_);
  }
}

void G1Sim2RealEnv::run() {
  runControlLoop();
}
