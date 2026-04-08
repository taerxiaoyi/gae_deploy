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
  robot_backend_           = RobotBackendRegistry::instance().create(robotName_, cfg_, net_interface_, hands_type_);
  robot_backend_->initChannel();
}

void Sim2RealEnv::updateRobotState() {
  if(!robot_backend_->getRawState(robot_backend_raw_state_)) return;

  Eigen::Vector3f root_pos = Eigen::Vector3f::Zero();  // currently set 0
  Eigen::Vector3f root_vel = Eigen::Vector3f::Zero();  // currently set 0

  // Insert Root Pose 
  gc_.segment(0, 3) = root_pos;
  gc_.segment(3, 4) = robot_backend_raw_state_.root_quat;
  // Insert Root Velocity 
  gv_.segment(0, 3) = root_vel;
  gv_.segment(3, 3) = robot_backend_raw_state_.root_ang_vel;

  // Hands State (TODO) currently set 0
  Eigen::VectorXf hands_pos = Eigen::VectorXf::Zero(handsDim_);
  Eigen::VectorXf hands_vel = Eigen::VectorXf::Zero(handsDim_);

  // construct full_position and full_velocity（joint + hands）
  Eigen::VectorXf full_position = tools::concatJointAndHand(robot_backend_raw_state_.joint_pos, hands_pos, jointDim_, handsDim_);
  Eigen::VectorXf full_velocity = tools::concatJointAndHand(robot_backend_raw_state_.joint_vel, hands_vel, jointDim_, handsDim_);

  if (handsDim_ > 0) { // reorder hands position
    const auto& hand_cfg = cfg_->getHandsConfig(cfg_->hands_type);
    gc_.tail(actuatorDim_) = tools::resolveCompatibilityConcat(full_position, hand_cfg.joint_concat_index);
    gv_.tail(actuatorDim_) = tools::resolveCompatibilityConcat(full_velocity, hand_cfg.joint_concat_index);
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

  if (handsDim_ > 0) {
    robot_backend_action_.hands.joint_pos.setZero();
    robot_backend_action_.hands.joint_vel.setZero();
    robot_backend_action_.hands.kp.setZero();
    robot_backend_action_.hands.kd.setConstant(SAFE_KD);
    robot_backend_action_.hands.torque.setZero();
  }

  while (listenerPtr_ && listenerPtr_->gamepad_.moveto_default_pos_btn.pressed != 1 && listenerPtr_->gamepad_.mocap_cmd_moveto_default_pos_btn.pressed != 1 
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

    if (handsDim_ > 0) {
      robot_backend_action_.hands.joint_pos.setZero();
      robot_backend_action_.hands.joint_vel.setZero();
      robot_backend_action_.hands.kp = handsPGain;
      robot_backend_action_.hands.kd = handsDGain;
      robot_backend_action_.hands.torque.setZero();
    }
    robot_backend_->sendAction(robot_backend_action_);
    moveToDefaultPosTimer.wait();
  }
  FRC_INFO("[Sim2RealEnv.moveToDefaultPos] predefine:reached_default_position");
  return true;
}

bool Sim2RealEnv::defaultPosState() {
  DBG_INFO("[Sim2RealEnv.defaultPosState] Enter default pos state and perform warming up");
  FRC_HIGHLIGHT("[Sim2RealEnv.defaultPosState] predefine:waiting_button_a");
  Timer defaultPosStateTimer(control_dt_);
  const auto& default_joint_pos = cfg_->default_angles;

  while (listenerPtr_ && listenerPtr_->gamepad_.start_policy_btn.pressed != 1 && listenerPtr_->gamepad_.mocap_cmd_start_policy_btn.pressed != 1
#ifdef USE_WEBCTRL
    && listenerPtr_->web_command_.cmds != WR_GAE_WebCmds_FOLLOW_START
#endif
  ) {
    if(!isRunning()) return false;
    
    robot_backend_action_.joint_pos = cfg_->default_angles;
    robot_backend_action_.joint_vel.setZero();
    robot_backend_action_.kp        = jointPGain;
    robot_backend_action_.kd        = jointDGain;
    robot_backend_action_.torque.setZero();

    if (handsDim_ > 0) {
      robot_backend_action_.hands.joint_pos.setZero();
      robot_backend_action_.hands.joint_vel.setZero();
      robot_backend_action_.hands.kp = handsPGain;
      robot_backend_action_.hands.kd = handsDGain;
    }
    robot_backend_->sendAction(robot_backend_action_);
    BaseEnv::warmUpOnce();
    defaultPosStateTimer.wait();
  }
  FRC_HIGHLIGHT("[Sim2RealEnv.defaultPosState] predefine:button_a_received");
  return true;
}

bool Sim2RealEnv::isRunning() const {
  // emergency stop
  if (listenerPtr_ && listenerPtr_->gamepad_.emergency_btn.pressed == 1){
    FRC_INFO("[Sim2RealEnv.isRunning] Emergency Stop! at " << run_count << " count");
    return false;
  }

  if (listenerPtr_ && listenerPtr_->gamepad_.mocap_cmd_emergency_btn.pressed == 1){
    FRC_INFO("[Sim2RealEnv.isRunning] Emergency Stop! at " << run_count << " count");
    return false;
  }
  
#ifdef USE_WEBCTRL
  // emergency stop from webctrl
  if (listenerPtr_ && ( listenerPtr_->web_command_.cmds == WR_GAE_WebCmds_KILL_PROGRAM || listenerPtr_->spec_cmds_.cmds == WR_GAE_SpecCmds_EStop)){
    if (listenerPtr_->spec_cmds_.cmds == WR_GAE_SpecCmds_EStop) is_crouch = true;
    FRC_INFO("[Sim2RealEnv.isRunning] predefine:emergency_stop" << run_count << " count");
    return false;
  }
#endif

  // check if robot still in connection
  if(!robot_backend_->isConnected()){
    FRC_ERROR("[Sim2RealEnv.isRunning] predefine:robot_disconnected_lowstate_timeout");
    return false;
  }
  return running_;
}

void Sim2RealEnv::applyAction(const jointCMD& cmd) {
  updateRobotState();
  // resolveCompatibilitySplit
  const auto& hand_cfg = cfg_->getHandsConfig(cfg_->hands_type);
  Eigen::VectorXf position_vec = Eigen::Map<const Eigen::VectorXf>(cmd.data.position, actuatorDim_);
  auto [joint_pos, hands_joint_pos] = tools::resolveCompatibilitySplit(position_vec, hand_cfg.joint_split_index);

  Eigen::VectorXf vel_vec = Eigen::Map<const Eigen::VectorXf>(cmd.data.velocity, actuatorDim_);
  auto [joint_vel, hands_joint_vel] = tools::resolveCompatibilitySplit(vel_vec, hand_cfg.joint_split_index);

  Eigen::VectorXf kp_vec = Eigen::Map<const Eigen::VectorXf>(cmd.data.kp, actuatorDim_);
  auto [joint_kp, hands_joint_kp] = tools::resolveCompatibilitySplit(kp_vec, hand_cfg.joint_split_index);

  Eigen::VectorXf kd_vec = Eigen::Map<const Eigen::VectorXf>(cmd.data.kd, actuatorDim_);
  auto [joint_kd, hands_joint_kd] = tools::resolveCompatibilitySplit(kd_vec, hand_cfg.joint_split_index);

  // blend variable
  static bool in_blending = true;
  static auto blend_start = std::chrono::steady_clock::now();
  static double blend_duration = 0.2; // s
  if (in_blending) { // check if in blending phrase
    double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - blend_start).count();
    double alpha = std::min(1.0, elapsed / blend_duration);

    robot_backend_action_.joint_pos = (1.0 - alpha) * cfg_->default_angles + alpha * joint_pos;
    robot_backend_action_.joint_vel = alpha * joint_vel;
    robot_backend_action_.kp        = joint_kp;
    robot_backend_action_.kd        = joint_kd;
    robot_backend_action_.torque.setZero();

    if (alpha >= 1.0) {
      in_blending = false;
      DBG_INFO("[Sim2RealEnv.applyAction] Blending finished, policy fully in control.");
    }
  } else { // blend end
    robot_backend_action_.joint_pos = joint_pos;
    robot_backend_action_.joint_vel = joint_vel;
    robot_backend_action_.kp        = joint_kp;
    robot_backend_action_.kd        = joint_kd;
    robot_backend_action_.torque.setZero();
  }

  if (handsDim_ > 0) {
    robot_backend_action_.hands.joint_pos = hands_joint_pos;
    robot_backend_action_.hands.joint_vel = hands_joint_vel;
    robot_backend_action_.hands.kp        = hands_joint_kp;
    robot_backend_action_.hands.kd        = hands_joint_kd;
    robot_backend_action_.hands.torque.setZero();
  }
  robot_backend_->sendAction(robot_backend_action_);

  // get keypoints
  Eigen::VectorXf visualization = state_machine_->getTaskVisualization();
  robot_backend_->publishKeypoints(visualization);
}

void Sim2RealEnv::handsControlLoop(){
  RateLimiter handsControlTimer(cfg_->hands_control_hz, "hands control loop");
  DBG_INFO("[Sim2RealEnv.handsControlLoop] Hands control loop started with frequency: " << cfg_->hands_control_hz << " Hz");
  
  robot_backend_hands_ = CustomTypes::RobotBackendHands(handsDim_);
  const auto& hand_cfg = cfg_->getHandsConfig(cfg_->hands_type);
  robot_backend_hands_.kp.segment(0, hand_cfg.left_hand_num_dof) = hand_cfg.kp_left;
  robot_backend_hands_.kp.segment(hand_cfg.left_hand_num_dof, hand_cfg.right_hand_num_dof) = hand_cfg.kp_right;
  robot_backend_hands_.kd.segment(0, hand_cfg.left_hand_num_dof) = hand_cfg.kd_left;
  robot_backend_hands_.kd.segment(hand_cfg.left_hand_num_dof, hand_cfg.right_hand_num_dof) = hand_cfg.kd_right;

  mocap_subscriber_ = std::make_unique<MocapMsgSubscriber>(30.0f, 9, cfg_);

  while (isRunning()) {
    auto msg = mocap_subscriber_->subscribeHand();
    if (!msg.enable) continue;
    for (int i = 0; i < handsDim_; ++i) robot_backend_hands_.joint_pos[i] = msg.joints[i + 1];
    robot_backend_->sendHandCmd(robot_backend_hands_);
    handsControlTimer.wait();
  }
}

void Sim2RealEnv::run() {
  // split hand contorl logic here
  if(handsDim_ > 0) hands_thread_ = std::thread(&Sim2RealEnv::handsControlLoop, this);

  BaseEnv::runControlLoop();
  if (is_crouch == true) moveToCrouch();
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
    robot_backend_action_.joint_pos = init_dof_pos;
    robot_backend_action_.joint_pos[0]  = init_dof_pos[0] * (1.0f - alpha) + (cfg_->crouch_angles)[0] * alpha;
    robot_backend_action_.joint_pos[6]  = init_dof_pos[6] * (1.0f - alpha) + (cfg_->crouch_angles)[6] * alpha;
    robot_backend_action_.joint_pos[3]  = init_dof_pos[3] * (1.0f - alpha) + (cfg_->crouch_angles)[3] * alpha;
    robot_backend_action_.joint_pos[9]  = init_dof_pos[9] * (1.0f - alpha) + (cfg_->crouch_angles)[9] * alpha;
    robot_backend_action_.joint_pos[14] = init_dof_pos[14] * (1.0f - alpha) + (cfg_->crouch_angles)[14] * alpha;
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
    moveToCrouchTimer.wait();
  }
  // TODO
  FRC_INFO("[Sim2RealEnv.moveToCrouch] Reached crouch position.");
}

void Sim2RealEnv::stop() {
  running_ = false;
  if (hands_thread_.joinable()) {
    hands_thread_.join(); 
  }
}

