// sim2/real/sim2real_env.cpp
#include "sim2/real/sim2real_env.h"

Sim2RealEnv::Sim2RealEnv(const std::string& net_interface,
                         std::shared_ptr<const BaseRobotConfig> cfg,
                         std::shared_ptr<StateMachine> state_machine)
    : BaseEnv(cfg, state_machine),
      net_interface_(net_interface)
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
  FRC_INFO("[Sim2RealEnv.zeroTorqueState] predefine:enter_zero_torque");
  FRC_HIGHLIGHT("[Sim2RealEnv.zeroTorqueState] predefine:waiting_start_signal");
  Timer zeroTorqueStateTimer(control_dt_);

  constexpr float SAFE_KD = 1.0f;  

  robot_backend_action_.joint_pos.setZero();
  robot_backend_action_.joint_vel.setZero();
  robot_backend_action_.kp.setZero();
  robot_backend_action_.kd.setConstant(SAFE_KD);
  robot_backend_action_.torque.setZero();

  updateRobotState();
  Eigen::VectorXf tau_cmd_est =(robot_backend_action_.joint_pos - robot_backend_raw_state_.joint_pos).cwiseProduct(robot_backend_action_.kp)
                              + (robot_backend_action_.joint_vel - robot_backend_raw_state_.joint_vel).cwiseProduct(robot_backend_action_.kd);
  writeRealJointLog(tau_cmd_est);

  while (listenerPtr_ && listenerPtr_->gamepad_.moveto_default_pos_btn.pressed != 1 && listenerPtr_->gamepad_.mocap_cmd_moveto_default_pos_btn.pressed != 1 && cfg_->start == false
#ifdef USE_WEBCTRL
    && listenerPtr_->web_command_.cmds != WR_GAE_WebCmds_READY_POSE
#endif
  ) {
    if(!isRunning()) return false;

    robot_backend_->sendAction(robot_backend_action_);
    zeroTorqueStateTimer.wait();
  }
  FRC_HIGHLIGHT("[Sim2RealEnv.zeroTorqueState] predefine:start_signal_received");
  return true;
}

bool Sim2RealEnv::moveHandsToClosePos() {
  if (handsDim_ <= 0) return true;
  
  FRC_INFO("[Sim2RealEnv.moveHandsToClosePos] predefine:moving_hands_to_close_position");
  Timer moveHandsToClosePosTimer(control_dt_);

  // init hands 
  robot_backend_action_.hands.joint_pos.setZero();
  robot_backend_action_.hands.joint_vel.setZero();
  robot_backend_action_.hands.kp = handsPGain;
  robot_backend_action_.hands.kd = handsDGain;
  robot_backend_action_.hands.torque.setZero();

  const float total_time = 3.0f;
  const int num_step     = static_cast<int>(total_time / control_dt_);
  const int num_phase    = 3; 
  const int phase_step   = num_step / num_phase;

  // move hands to close pos
  for (int i = 0; i < num_step; ++i) {
    if(!isRunning()) return false;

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
  FRC_INFO("[Sim2RealEnv.moveToDefaultPos] predefine:moving_default_position");
  Timer moveToDefaultPosTimer(control_dt_);

  updateRobotState();
  const float total_time = 2.0f;
  int num_step = static_cast<int>(total_time / control_dt_);
  Eigen::VectorXf init_dof_pos = robot_backend_raw_state_.joint_pos;

  // move to default pos
  for (int i = 0; i < num_step; ++i) {
    if(!isRunning()) return false;

    float alpha = static_cast<float>(i + 1) / num_step;
    robot_backend_action_.joint_pos = init_dof_pos * (1.0f - alpha) + cfg_->default_angles * alpha;
    robot_backend_action_.joint_vel.setZero();
    robot_backend_action_.kp        = jointPGain;
    robot_backend_action_.kd        = jointDGain;
    robot_backend_action_.torque.setZero();
    robot_backend_->sendAction(robot_backend_action_);

    Eigen::VectorXf tau_cmd_est =(robot_backend_action_.joint_pos - robot_backend_raw_state_.joint_pos).cwiseProduct(robot_backend_action_.kp)
                                + (robot_backend_action_.joint_vel - robot_backend_raw_state_.joint_vel).cwiseProduct(robot_backend_action_.kd);
    writeRealJointLog(tau_cmd_est);

    if (handsDim_ > 0){
      hands_backend_->getMocapCloseHandsAction(robot_backend_action_.hands);
      hands_backend_->processHandsAction(robot_backend_action_.hands);
      hands_backend_->sendHandCmd(robot_backend_action_.hands);
    }
    moveToDefaultPosTimer.wait();
  }

  // sleep(5);
  if (cfg_->robot_name == "kepler_k2"){
    updateRobotState();
    Eigen::VectorXf now_dof_pos = robot_backend_raw_state_.joint_pos;
    Eigen::VectorXf dof_pos_gap(28);
    dof_pos_gap << 
        0.05f, 0.05f, 0.05f, 0.05f, 0.1f, 0.05f,
        0.05f, 0.05f, 0.05f, 0.05f, 0.1f, 0.05f,
        0.05f, 0.05f,
        0.05f, 0.1f, 0.05f, 0.2f, 0.05f, 0.05f, 0.1f,
        0.05f, 0.1f, 0.05f, 0.2f, 0.05f, 0.05f, 0.1f;

    std::cout << setw(8) << "|" << setw(14) << "now_dof_pos" << "|" << setw(14)  << "default_pos" << "|" << setw(14) << "abs(gap)" << "|" << setw(14)  << "set_gap" << "|" << std::endl;
    for (int i = 0; i < jointDim_; ++i) {
      std::cout << setw(5) << i << ": |" << setw(14) << now_dof_pos[i] << "|" << setw(14)  << cfg_->default_angles[i] << "|" << setw(14) <<  fixed << setprecision(6) << abs(now_dof_pos[i] - cfg_->default_angles[i]) << "|" << setw(14)  << dof_pos_gap[i] << "|" << std::endl;
      // if (abs(now_dof_pos[i] - cfg_->default_angles[i]) > dof_pos_gap[i]) return false;
    }
  }

  FRC_INFO("[Sim2RealEnv.moveToDefaultPos] predefine:reached_default_position");
  return true;
}

bool Sim2RealEnv::defaultPosState() {
  DBG_INFO("[Sim2RealEnv.defaultPosState] Enter default pos state and perform warming up");
  FRC_HIGHLIGHT("[Sim2RealEnv.defaultPosState] predefine:waiting_button_a");
  Timer defaultPosStateTimer(control_dt_);

  Eigen::VectorXf init_dof_pos;
  if(cfg_->enable_move_to_default_pose) {
    init_dof_pos = cfg_->default_angles;
  } else {
    updateRobotState();
    init_dof_pos = robot_backend_raw_state_.joint_pos;
  }

  while (listenerPtr_ && listenerPtr_->gamepad_.start_policy_btn.pressed != 1 && listenerPtr_->gamepad_.mocap_cmd_start_policy_btn.pressed != 1 && cfg_->actor == false
#ifdef USE_WEBCTRL
    && listenerPtr_->web_command_.cmds != WR_GAE_WebCmds_FOLLOW_START
#endif
  ) {
    if(!isRunning()) return false;
    updateRobotState();
    robot_backend_action_.joint_pos = init_dof_pos;
    robot_backend_action_.joint_vel.setZero();
    robot_backend_action_.kp        = jointPGain;
    robot_backend_action_.kd        = jointDGain;
    robot_backend_action_.torque.setZero();
    robot_backend_->sendAction(robot_backend_action_);

    Eigen::VectorXf tau_cmd_est =(robot_backend_action_.joint_pos - robot_backend_raw_state_.joint_pos).cwiseProduct(robot_backend_action_.kp)
                                + (robot_backend_action_.joint_vel - robot_backend_raw_state_.joint_vel).cwiseProduct(robot_backend_action_.kd);
    writeRealJointLog(tau_cmd_est);

    if (handsDim_ > 0){
      hands_backend_->getMocapCloseHandsAction(robot_backend_action_.hands);
      hands_backend_->processHandsAction(robot_backend_action_.hands);
      hands_backend_->sendHandCmd(robot_backend_action_.hands);
    }
    BaseEnv::warmUpOnce();
    defaultPosStateTimer.wait();
  }
  FRC_HIGHLIGHT("[Sim2RealEnv.defaultPosState] predefine:button_a_received");
#ifdef USE_WEBCTRL
  if (cfg_->enable_webctrl){
    model_heart_ = std::make_unique<ModelHeart>(cfg_);
    std::thread([this]() {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      state_machine_->changeTaskFlags();
    }).detach();
  }
#endif
  return true;
}

bool Sim2RealEnv::isRunning() const {
  // emergency stop
  if (cfg_->stop == true) {
    is_zero_state = true;
    FRC_INFO("[Sim2RealEnv.isRunning] Emergency Stop! at " << run_count << " count");
    return false;
  }

  if (listenerPtr_ && listenerPtr_->gamepad_.emergency_btn.pressed == 1){
    FRC_INFO("[Sim2RealEnv.isRunning] Emergency Stop! at " << run_count << " count");
    return false;
  }

  if (listenerPtr_ && listenerPtr_->gamepad_.mocap_cmd_emergency_btn.pressed == 1){
    FRC_INFO("[Sim2RealEnv.isRunning] Emergency Stop! at " << run_count << " count");
    return false;
  }
  
#ifdef USE_WEBCTRL
  // model stop from webctrl
  if (listenerPtr_ && listenerPtr_->web_command_.cmds == WR_GAE_WebCmds_KILL_PROGRAM) {
    FRC_INFO("[Sim2RealEnv.isRunning] predefine:kill_model" << run_count << " count");
    return false;
  }

  if (listenerPtr_ && listenerPtr_->spec_cmds_.cmds == WR_GAE_SpecCmds_Stop) {
    is_zero = true;
    FRC_INFO("[Sim2RealEnv.isRunning] predefine:zero_stop" << run_count << " count");
    return false;
  }

  if (listenerPtr_ && listenerPtr_->spec_cmds_.cmds == WR_GAE_SpecCmds_Crouch){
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

void Sim2RealEnv::initRealJointLogger() {
  if (real_joint_logger_initialized_) return;

  real_joint_log_start_time_ = std::chrono::steady_clock::now();

  real_joint_names_.clear();

  if (static_cast<int>(cfg_->env_joint_names.size()) == jointDim_) {
    real_joint_names_ = cfg_->env_joint_names;
  } else {
    for (int i = 0; i < jointDim_; ++i) {
      real_joint_names_.push_back("joint_" + std::to_string(i));
    }
  }

  std::string str = state_machine_->tasks_[state_machine_->current_task_]->task_cfg_->task_node_["base_dir_path"].as<std::string>();
  size_t pos = str.find_last_of('/');
  std::string last = (pos == std::string::npos) ? str : str.substr(pos + 1);

  std::string log_file = last + "_joint_log.csv";
  if (!cfg_->log_path.empty()) {
    log_file = cfg_->log_path + "/" + last + "_joint_log.csv";
  }

  real_joint_log_.open(log_file, std::ios::out);

  if (!real_joint_log_.is_open()) {
    real_joint_logger_initialized_ = false;
    return;
  }

  real_joint_log_ << "time";

  for (int i = 0; i < jointDim_; ++i) {
    const std::string& name = real_joint_names_[i];

    real_joint_log_
        << "," << name << "_q"
        << "," << name << "_dq"
        << "," << name << "_q_target"
        << "," << name << "_tau_cmd_est"
        << "," << name << "_tau_est";
  }

  real_joint_log_ << "\n";

  real_joint_logger_initialized_ = true;
}

void Sim2RealEnv::writeRealJointLog(const Eigen::VectorXf& tau_cmd_est) {
  initRealJointLogger();

  if (!real_joint_logger_initialized_ || !real_joint_log_.is_open()) {
    return;
  }

  const double t = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - real_joint_log_start_time_
  ).count();

  real_joint_log_ << std::fixed << std::setprecision(6) << t;

  for (int i = 0; i < jointDim_; ++i) {
    const float q = robot_backend_raw_state_.joint_pos[i];
    const float dq = robot_backend_raw_state_.joint_vel[i];
    const float q_target = robot_backend_action_.joint_pos[i];
    const float tau_cmd = tau_cmd_est[i];
    const float tau_est = robot_backend_raw_state_.joint_motor_tau_est[i];

    real_joint_log_
        << "," << q
        << "," << dq
        << "," << q_target
        << "," << tau_cmd
        << "," << tau_est;
  }

  real_joint_log_ << "\n";

  static int flush_counter = 0;
  flush_counter++;
  if (flush_counter >= 200) {
    real_joint_log_.flush();
    flush_counter = 0;
  }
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

    robot_backend_action_.joint_pos = (1.0 - alpha) * cfg_->default_angles + alpha * jointPTarget;
    robot_backend_action_.joint_vel = alpha * jointVTarget;
    robot_backend_action_.kp        = jointPGain;
    robot_backend_action_.kd        = jointDGain;
    robot_backend_action_.torque.setZero();

    if (alpha >= 1.0) {
      in_blending = false;
      DBG_INFO("[Sim2RealEnv.applyAction] Blending finished, policy fully in control.");
    }
  } else { // blend end
    robot_backend_action_.joint_pos = jointPTarget;
    robot_backend_action_.joint_vel = jointVTarget;
    robot_backend_action_.kp        = jointPGain;
    robot_backend_action_.kd        = jointDGain;
    robot_backend_action_.torque.setZero();
  }
  Eigen::VectorXf tau_cmd_est =(robot_backend_action_.joint_pos - robot_backend_raw_state_.joint_pos).cwiseProduct(robot_backend_action_.kp)
                              + (robot_backend_action_.joint_vel - robot_backend_raw_state_.joint_vel).cwiseProduct(robot_backend_action_.kd);
  writeRealJointLog(tau_cmd_est);
  robot_backend_->sendAction(robot_backend_action_);

  // publish keypoints
  auto visualization = state_machine_->getTaskVisualization();
  robot_backend_->publishKeypoints(visualization);

  // publish used mocap msg 
  auto msg = state_machine_->getTaskMocapMsg(); 
  robot_backend_->publishMocapUsedMsg(msg);
}

void Sim2RealEnv::SendHandsAction(){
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
  if (is_zero_state == true) zeroTorqueState();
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
