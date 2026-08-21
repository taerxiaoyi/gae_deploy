// sim2/real/sim2real_env.cpp
#include "sim2/real/sim2real_env.h"

Sim2RealEnv::Sim2RealEnv(std::shared_ptr<const BaseRobotConfig> cfg,
                         std::shared_ptr<StateMachine> state_machine)
    : BaseEnv(cfg, state_machine),
      net_interface_(cfg->terminal_config.net)
{  
  initWorld();
  robot_backend_->waitForLowState();
  updateRobotState();
  DBG_INFO("[Sim2RealEnv.Const] Sim2RealEnv Ready.");
}

void Sim2RealEnv::initWorld() {
  BaseEnv::initWorld();
  robot_backend_raw_state_ = CustomTypes::RobotBackendRawState(jointDim_);
  robot_backend_action_    = CustomTypes::RobotBackendAction(jointDim_, handsDim_);
  robot_backend_           = RobotBackendRegistry::instance().create(cfg_, net_interface_);
  robot_backend_->initChannel();
  hands_backend_->initHandsCMDChannel();
}

void Sim2RealEnv::updateRobotState() {
  if(!robot_backend_->getRawState(robot_backend_raw_state_)) return;

  Eigen::Vector3f root_pos = Eigen::Vector3f::Zero();  // currently set 0

  // Insert Root Pose 
  gc_.segment(0, 3) = root_pos;
  gc_.segment(3, 4) = robot_backend_raw_state_.root_quat;
  // Insert Root Velocity 
  gv_.segment(0, 3) = robot_backend_raw_state_.root_lin_vel;
  gv_.segment(3, 3) = robot_backend_raw_state_.root_ang_vel;

  // Hands State (TODO) currently set 0
  Eigen::VectorXf hands_pos = Eigen::VectorXf::Zero(handsDim_);
  Eigen::VectorXf hands_vel = Eigen::VectorXf::Zero(handsDim_);

  // construct full_position and full_velocity（joint + hands）
  Eigen::VectorXf full_position = tools::concatJointAndHand(robot_backend_raw_state_.joint_pos, hands_pos, jointDim_, handsDim_);
  Eigen::VectorXf full_velocity = tools::concatJointAndHand(robot_backend_raw_state_.joint_vel, hands_vel, jointDim_, handsDim_);

  if (handsDim_ > 0) { // reorder hands position
    gc_.tail(actuatorDim_) = tools::resolveCompatibilityConcat(full_position, joint_concat_index_);
    gv_.tail(actuatorDim_) = tools::resolveCompatibilityConcat(full_velocity, joint_concat_index_);
  } else {
    gc_.tail(actuatorDim_) = full_position;
    gv_.tail(actuatorDim_) = full_velocity;
  }

  // update robotStatus
  if (robotStatusBufferPtr_) {
    robotStatus status;
    memcpy(status.data.position, gc_.data(), gcDim_ * sizeof(float));
    memcpy(status.data.velocity, gv_.data(), gvDim_ * sizeof(float));
    status.data.timestamp = robot_backend_raw_state_.tick;  
    robotStatusBufferPtr_->SetData(status);
  }
}

bool Sim2RealEnv::zeroTorqueState() {
  if (!cfg_->enable_zero_torque_state) {
    FRC_INFO("[Sim2RealEnv.zeroTorqueState] skip zero torque state");
    return true;
  }

  update_runtime_phase(RuntimePhase::SendingZeroTorqueAndWaitingReadyPoseSignal);
  FRC_INFO("[Sim2RealEnv.zeroTorqueState] predefine:enter_zero_torque");
  FRC_HIGHLIGHT("[Sim2RealEnv.zeroTorqueState] predefine:waiting_start_signal");
  Timer zeroTorqueStateTimer(control_dt_);

  constexpr float SAFE_KD = 1.0f;  

  robot_backend_action_.joint_pos.setZero();
  robot_backend_action_.joint_vel.setZero();
  robot_backend_action_.kp.setZero();
  robot_backend_action_.kd.setConstant(SAFE_KD);
  robot_backend_action_.torque.setZero();

  while (listenerPtr_ && !listenerPtr_->isCommandRequested(hardware::Command::MoveToReadyPose)) {
    if(!isRunning()) return false;
    
    updateRobotState();
    robot_backend_->sendAction(robot_backend_action_);
    BaseEnv::warmUpOnce();
    publishMocapKeypoints();
    zeroTorqueStateTimer.wait();
  }
  FRC_HIGHLIGHT("[Sim2RealEnv.zeroTorqueState] predefine:start_signal_received");
  return true;
}

bool Sim2RealEnv::moveHandsToClosePos() {
  if (handsDim_ <= 0) return true;

  update_runtime_phase(RuntimePhase::MovingHandsToSafePose);
  FRC_INFO("[Sim2RealEnv.moveHandsToClosePos] predefine:moving_hands_to_close_position");
  Timer moveHandsToClosePosTimer(control_dt_);

  // init hands 
  robot_backend_action_.hands.joint_pos.setZero();
  robot_backend_action_.hands.joint_vel.setZero();
  robot_backend_action_.hands.kp = handsPGain;
  robot_backend_action_.hands.kd = handsDGain;
  robot_backend_action_.hands.torque.setZero();

  const float total_time = 2.0f;
  const int num_step     = static_cast<int>(total_time / control_dt_);
  const int num_phase    = 3; 
  const int phase_step   = num_step / num_phase;

  if (cfg_->enable_zero_torque_state) {
    FRC_INFO("[Sim2RealEnv.moveHandsToClosePos] keep zero-torque body command active...");
  }

  // move hands to close pos
  for (int i = 0; i < num_step; ++i) {
    if(!isRunning()) return false;

    // keep sending zero torque commands
    if (cfg_->enable_zero_torque_state) robot_backend_->sendAction(robot_backend_action_);

    int phase = i / phase_step;

    if (phase == 0) hands_backend_->getMocapOpenHandsAction(robot_backend_action_.hands);
    else if (phase == 1) hands_backend_->getMocapCloseFingersAction(robot_backend_action_.hands);
    else hands_backend_->getMocapCloseHandsAction(robot_backend_action_.hands);
    
    hands_backend_->processHandsAction(robot_backend_action_.hands);
    hands_backend_->sendHandCmd(robot_backend_action_.hands);
    moveHandsToClosePosTimer.wait();
  }
  FRC_INFO("[Sim2RealEnv.moveHandsToClosePos] predefine:hands_reached_close_position");
  return true;
}

bool Sim2RealEnv::moveToDefaultPos() {
  if (!cfg_->enable_move_to_default_pose) {
    FRC_INFO("[Sim2RealEnv.moveToDefaultPos] skip move to default pose");
    return true;
  }

  update_runtime_phase(RuntimePhase::MovingToReadyPose);
  FRC_INFO("[Sim2RealEnv.moveToDefaultPos] predefine:moving_default_position");
  Timer moveToDefaultPosTimer(control_dt_);

  updateRobotState();
  const float total_time = 2.0f;
  int num_step = static_cast<int>(total_time / control_dt_);
  Eigen::VectorXf init_dof_pos = robot_backend_raw_state_.joint_pos;

  // move to default pos
  for (int i = 0; i < num_step; ++i) {
    if(!isRunning()) return false;
    updateRobotState();
    
    float alpha = static_cast<float>(i + 1) / num_step;
    robot_backend_action_.joint_pos = init_dof_pos * (1.0f - alpha) + cfg_->default_angles * alpha;
    robot_backend_action_.joint_vel.setZero();
    robot_backend_action_.kp        = jointPGain;
    robot_backend_action_.kd        = jointDGain;
    robot_backend_action_.torque.setZero();
    robot_backend_->sendAction(robot_backend_action_);

    if (handsDim_ > 0){
      hands_backend_->getMocapCloseHandsAction(robot_backend_action_.hands);
      hands_backend_->processHandsAction(robot_backend_action_.hands);
      hands_backend_->sendHandCmd(robot_backend_action_.hands);
    }
    BaseEnv::warmUpOnce();
    publishMocapKeypoints();
    moveToDefaultPosTimer.wait();
  }
  FRC_INFO("[Sim2RealEnv.moveToDefaultPos] predefine:reached_default_position");
  return true;
}

bool Sim2RealEnv::defaultPosState() {
  DBG_INFO("[Sim2RealEnv.defaultPosState] Enter default pos state and perform warming up");
  if (!cfg_->enable_auto_enter_policy) {
    update_runtime_phase(RuntimePhase::WaitingStartSignal);
    FRC_HIGHLIGHT("[Sim2RealEnv.defaultPosState] predefine:waiting_button_a");
  }
  Timer defaultPosStateTimer(control_dt_);

  Eigen::VectorXf init_dof_pos;
  if(cfg_->enable_move_to_default_pose) {
    init_dof_pos = cfg_->default_angles;
  } else {
    updateRobotState();
    init_dof_pos = robot_backend_raw_state_.joint_pos;
  }

  const float total_time = 1.0f;
  int num_step = static_cast<int>(total_time / control_dt_);
  int current_step = 0;

  while (listenerPtr_ && !listenerPtr_->isCommandRequested(hardware::Command::StartPolicy)) {
    if(!isRunning()) return false;
    updateRobotState();
    robot_backend_action_.joint_pos = init_dof_pos;
    robot_backend_action_.joint_vel.setZero();
    robot_backend_action_.kp        = jointPGain;
    robot_backend_action_.kd        = jointDGain;
    robot_backend_action_.torque.setZero();
    if (cfg_->enable_keep_init_dof_pos) robot_backend_->sendAction(robot_backend_action_);

    if (handsDim_ > 0){
      hands_backend_->getMocapCloseHandsAction(robot_backend_action_.hands);
      hands_backend_->processHandsAction(robot_backend_action_.hands);
      hands_backend_->sendHandCmd(robot_backend_action_.hands);
    }
    BaseEnv::warmUpOnce();
    publishMocapKeypoints();
    
    current_step++;
    if (cfg_->enable_auto_enter_policy && current_step >= num_step) break;
    defaultPosStateTimer.wait();
  }
  if (cfg_->enable_auto_enter_policy) FRC_HIGHLIGHT("[Sim2RealEnv.defaultPosState] Enter policy automatically");
  else FRC_HIGHLIGHT("[Sim2RealEnv.defaultPosState] predefine:button_a_received");
  
#ifdef USE_WEBCTRL
  model_heart_ = std::make_unique<ModelHeart>(cfg_);
  std::thread([this]() {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    state_machine_->changeTaskFlags();
  }).detach();
#endif

  return true;
}

void Sim2RealEnv::publishMocapKeypoints(){
  // publish keypoints
  auto visualization = state_machine_->getTaskVisualization();
  robot_backend_->publishKeypoints(visualization);
}

bool Sim2RealEnv::isRunning() const {
  // emergency stop
  if (listenerPtr_ && listenerPtr_->isCommandRequested(hardware::Command::EmergencyStop)){
    FRC_INFO("[Sim2RealEnv.isRunning] Emergency Stop! at " << run_count << " count");
    return false;
  }

#ifdef USE_WEBCTRL
  // model stop from webctrl
  if (listenerPtr_ && listenerPtr_->isCommandRequested(hardware::Command::KillProgram)) {
    FRC_INFO("[Sim2RealEnv.isRunning] predefine:kill_model" << run_count << " count");
    return false;
  }

  if (listenerPtr_ && listenerPtr_->isCommandRequested(hardware::Command::ZeroStop)) {
    is_zero = true;
    FRC_INFO("[Sim2RealEnv.isRunning] predefine:zero_stop" << run_count << " count");
    return false;
  }

  if (listenerPtr_ && listenerPtr_->isCommandRequested(hardware::Command::CrouchStop)){
    is_crouch = true;
    FRC_INFO("[Sim2RealEnv.isRunning] predefine:crouch_stop" << run_count << " count");
    return false;
  }
#endif

  // check if robot still in connection
  if(!robot_backend_->isConnected()){
    FRC_ERROR("[Sim2RealEnv.isRunning] predefine:robot_disconnected_lowstate_timeout");
    return false;
  }
  return running_.load();
}

void Sim2RealEnv::applyAction(const jointCMD& cmd) {
  updateRobotState();
  BaseEnv::parseCMDData(cmd, false);

  // blend variable
  static bool in_blending = true;
  static auto blend_start = std::chrono::steady_clock::now();
  static double blend_duration = 0.2; // s
  if (in_blending) { // check if in blending phrase
    double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - blend_start).count();
    double alpha = std::min(1.0, elapsed / blend_duration);

    robot_backend_action_.joint_pos = (1.0 - alpha) * robot_backend_raw_state_.joint_pos + alpha * jointPTarget;
    robot_backend_action_.joint_vel = alpha * jointVTarget;

    if (alpha >= 1.0) {
      in_blending = false;
      DBG_INFO("[Sim2RealEnv.applyAction] Blending finished, policy fully in control.");
    }
  } else { // blend end
    robot_backend_action_.joint_pos = jointPTarget;
    robot_backend_action_.joint_vel = jointVTarget;
  }

  robot_backend_action_.kp = jointPGain;
  robot_backend_action_.kd = jointDGain;
  robot_backend_action_.torque.setZero();

  robot_backend_->sendAction(robot_backend_action_);

  // publish keypoints
  publishMocapKeypoints();
  // publish used mocap msg 
  auto msg = state_machine_->getTaskMocapMsg(); 
  robot_backend_->publishMocapUsedMsg(msg);
}

void Sim2RealEnv::sendHandsAction(){
  hands_backend_->sendHandCmd(robot_backend_hands_);
  if (cfg_->enable_hands_state_publish) hands_backend_->publishHandsState();
  if (cfg_->enable_hands_cmd_publish) hands_backend_->publishHandsCmd(robot_backend_hands_);
}

void Sim2RealEnv::run() {
  // split hand contorl logic here
  if (handsDim_ > 0) {
    if (cfg_->enable_hands_state_publish) {
      hands_backend_->initHandsStatePublisher();
      hands_backend_->initHandStateChannel();
    }

    if (cfg_->enable_hands_cmd_publish) hands_backend_->initHandsCmdPublisher();

    hands_thread_ = std::thread(&BaseEnv::handsControlLoop, this);
  }
  if(cfg_->enable_head_gimbal_control) head_gimbal_thread_  = std::thread(&BaseEnv::headGimbalControlLoop, this);

  BaseEnv::runControlLoop();
  if (is_crouch == true) moveToCrouch();
  if (is_zero == true) moveToZero();
}

void Sim2RealEnv::setUserInputPtr(std::shared_ptr<Listener> listener){
  BaseEnv::setUserInputPtr(listener);
  robot_backend_->setUserInputPtr(listener);
}

void Sim2RealEnv::moveToCrouch() {
  FRC_INFO("[Sim2RealEnv.moveToCrouch] predefine:moving_default_position");
  Timer moveToCrouchTimer(control_dt_);

  updateRobotState();
  const float total_time = 2.0f;
  int num_step = static_cast<int>(total_time / control_dt_);
  Eigen::VectorXf init_dof_pos = robot_backend_raw_state_.joint_pos;

  // move to crouch pos
  for (int i = 0; i < num_step; ++i) {
    float alpha = static_cast<float>(i + 1) / num_step;
    robot_backend_action_.joint_pos     = init_dof_pos;
    robot_backend_action_.joint_pos[0]  = init_dof_pos[0] * (1.0f - alpha) + (cfg_->crouch_angles)[0] * alpha;
    robot_backend_action_.joint_pos[6]  = init_dof_pos[6] * (1.0f - alpha) + (cfg_->crouch_angles)[6] * alpha;
    robot_backend_action_.joint_pos[3]  = init_dof_pos[3] * (1.0f - alpha) + (cfg_->crouch_angles)[3] * alpha;
    robot_backend_action_.joint_pos[9]  = init_dof_pos[9] * (1.0f - alpha) + (cfg_->crouch_angles)[9] * alpha;
    robot_backend_action_.joint_pos[14] = init_dof_pos[14] * (1.0f - alpha) + (cfg_->crouch_angles)[14] * alpha;
    robot_backend_action_.joint_vel.setZero();
    robot_backend_action_.kp            = jointPGain * (1.0f - alpha);
    robot_backend_action_.kd            = jointDGain * (1.0f - alpha);
    robot_backend_action_.torque.setZero();
    robot_backend_->sendAction(robot_backend_action_);

    if (handsDim_ > 0) {
      robot_backend_action_.hands.joint_pos.setZero();
      robot_backend_action_.hands.joint_vel.setZero();
      robot_backend_action_.hands.kp = handsPGain;
      robot_backend_action_.hands.kd = handsDGain;
      robot_backend_action_.hands.torque.setZero();

      hands_backend_->sendHandCmd(robot_backend_action_.hands);
    }
    moveToCrouchTimer.wait();
  }
  // TODO
  FRC_INFO("[Sim2RealEnv.moveToCrouch] Reached crouch position.");
}

void Sim2RealEnv::moveToZero() {
  FRC_INFO("[Sim2RealEnv.moveToZero] predefine:moving_zero_position");
  Timer moveToZeroTimer(control_dt_);

  updateRobotState();
  const float total_time = 3.0f;
  int num_step = static_cast<int>(total_time / control_dt_);
  Eigen::VectorXf init_dof_pos = robot_backend_raw_state_.joint_pos;

  for (int i = 0; i < num_step; ++i) {
    float alpha = static_cast<float>(i + 1) / num_step;
    robot_backend_action_.joint_pos     = init_dof_pos;
    robot_backend_action_.joint_vel.setZero();
    robot_backend_action_.kp            = jointPGain * (1.0f - alpha);
    robot_backend_action_.kd            = jointDGain * (1.0f - alpha);
    robot_backend_action_.torque.setZero();

    if (handsDim_ > 0) {
      robot_backend_action_.hands.joint_pos.setZero();
      robot_backend_action_.hands.joint_vel.setZero();
      robot_backend_action_.hands.kp = handsPGain;
      robot_backend_action_.hands.kd = handsDGain;
      robot_backend_action_.hands.torque.setZero();
    }
    robot_backend_->sendAction(robot_backend_action_);
    moveToZeroTimer.wait();
  }
  FRC_INFO("[Sim2RealEnv.moveToZero] Reached zero position.");
}

bool Sim2RealEnv::checkIsGaeMode(){
  return robot_backend_->isGAEMode();
}