// sim2/simulator/sim2mujoco_env.cpp
#include "sim2/simulator/sim2mujoco_env.h"

Sim2MujocoEnv::Sim2MujocoEnv(std::shared_ptr<const BaseRobotConfig> cfg,
                             std::shared_ptr<StateMachine> state_machine)
    :BaseMujoco(),
     BaseEnv(cfg, state_machine)
{
  initWorld();
  FRC_INFO("[Sim2MujocoEnv.Const] Sim2MujocoEnv Ready.");
  setHeadless(cfg->terminal_config.headless);
}

void Sim2MujocoEnv::initWorld() {
  BaseEnv::initWorld();
  BaseMujoco::loadXMLFile(cfg_->getXMLPath(hands_type_));
  BaseMujoco::setSimulationTimestep(simulation_dt_);

  bool dimension_mismatch = false;
  std::ostringstream check_log;

  if (actuatorDim_ != mj_model_->nu) {
    dimension_mismatch = true;
    check_log << "  actuatorDim_ != nu → " << actuatorDim_ << " vs " << mj_model_->nu << "\n";
  }

  if (actuatorDim_ != jointDim_ + handsDim_) {
    dimension_mismatch = true;
    check_log << "  actuatorDim_ != jointDim_ + handsDim_ → " << actuatorDim_ << " vs " << (jointDim_ + handsDim_) << "\n";
  }

  if (gcDim_ != 7 + actuatorDim_) {
    dimension_mismatch = true;
    check_log << "  gcDim_ != 7 + actuatorDim_ → " << gcDim_ << " vs " << (7 + actuatorDim_) << "\n";
  }

  if (gvDim_ != 6 + actuatorDim_) {
    dimension_mismatch = true;
    check_log << "  gvDim_ != 6 + actuatorDim_ → " << gvDim_ << " vs " << (6 + actuatorDim_) << "\n";
  }

  if (dimension_mismatch) {
    FRC_ERROR("[Sim2MujocoEnv.initWorld] Model dimension mismatch:\n" << check_log.str());
    throw std::runtime_error("[Sim2MujocoEnv.initWorld] Model dimension mismatch:\n" + check_log.str());
  }
}

void Sim2MujocoEnv::updateRobotState() {
  float timestamp;
  {
    std::lock_guard<std::mutex> stateLock(state_lock_);

    // float base pose
    for (int i = 0; i < 7; ++i) gc_[i] = mj_data_->qpos[i];
    for (int i = 0; i < 6; ++i) gv_[i] = mj_data_->qvel[i];

    // active actuator
    for (int i = 0; i < actuatorDim_; ++i) {
      const int joint_id = mj_model_->actuator_trnid[2 * i];
      gc_[7 + i] = mj_data_->qpos[mj_model_->jnt_qposadr[joint_id]];
      gv_[6 + i] = mj_data_->qvel[mj_model_->jnt_dofadr[joint_id]];
    }

    joint_torques_ = Eigen::Map<Eigen::Matrix<mjtNum, Eigen::Dynamic, 1>>(mj_data_->ctrl, actuatorDim_).cast<float>();
    timestamp      = static_cast<float>(mj_data_->time);
  }

  if (robotStatusBufferPtr_) {
    robotStatus status;
    memcpy(status.data.position, gc_.data(), gcDim_ * sizeof(float));
    memcpy(status.data.velocity, gv_.data(), gvDim_ * sizeof(float));
    memcpy(status.data.jointTorques, joint_torques_.data(), actuatorDim_ * sizeof(float));
    status.data.timestamp = timestamp;
    robotStatusBufferPtr_->SetData(status);
  }
}

bool Sim2MujocoEnv::isRunning() const {
  return running_.load() && (headless_ || BaseMujoco::isViewerRunning());
}

void Sim2MujocoEnv::applyAction(const jointCMD& cmd) {
  BaseEnv::parseCMDData(cmd, false);

  Eigen::VectorXf hands_copy;
  {
    std::lock_guard<std::mutex> lock(hands_mutex_);
    hands_copy = handsPTarget;
  }
  // using new handsPTarget
  Eigen::VectorXf extended = tools::concatJointAndHand(jointPTarget, hands_copy, jointDim_, handsDim_);
  pTarget = tools::resolveCompatibilityConcat(extended, joint_concat_index_);
}

void Sim2MujocoEnv::step() {
  BaseEnv::runControlLoop();
}

void Sim2MujocoEnv::sendHandsAction(){
  std::lock_guard<std::mutex> lock(hands_mutex_);
  if(hands_type_ == "inspire_dfx") {
    for (int i = 0; i < handsDim_; ++i) handsPTarget[i] = 1 - robot_backend_hands_.joint_pos[i];
    handsPTarget[0] = 1 - robot_backend_hands_.joint_pos[5];
    handsPTarget[1] = 1 - robot_backend_hands_.joint_pos[4];
    handsPTarget[4] = 1 - robot_backend_hands_.joint_pos[1];
    handsPTarget[5] = 1 - robot_backend_hands_.joint_pos[0];
    
    handsPTarget[6]  = 1 - robot_backend_hands_.joint_pos[11];
    handsPTarget[7]  = 1 - robot_backend_hands_.joint_pos[10];
    handsPTarget[10] = 1 - robot_backend_hands_.joint_pos[7];
    handsPTarget[11] = 1 - robot_backend_hands_.joint_pos[6];
  } else {
    for (int i = 0; i < handsDim_; ++i) handsPTarget[i] = robot_backend_hands_.joint_pos[i];
  }
}

void Sim2MujocoEnv::run() {
  BaseMujoco::launchViewer();
  step_thread_ = std::thread(&Sim2MujocoEnv::step, this);
  if(handsDim_ > 0) hands_thread_ = std::thread(&BaseEnv::handsControlLoop, this);
  if(cfg_->enable_head_gimbal_control) head_gimbal_thread_  = std::thread(&BaseEnv::headGimbalControlLoop, this);
  
  RateLimiter renderTimer(1.0 / control_dt_, "mujoco render loop", false);
  while (isRunning()) {
    BaseMujoco::stepSimulation(int(control_dt_ / simulation_dt_)); 
    BaseMujoco::renderFrame();
    updateRobotState();
    renderTimer.wait();  
  }
}

void Sim2MujocoEnv::integrate() {
  
}

void Sim2MujocoEnv::computeAndApplyActuation(){
  std::lock_guard<std::mutex> actionLock(action_lock_);
  Eigen::VectorXf joint_pos(actuatorDim_);
  Eigen::VectorXf joint_vel(actuatorDim_);
  for (int i = 0; i < actuatorDim_; ++i) {
    const int joint_id = mj_model_->actuator_trnid[2 * i];
    joint_pos[i] = mj_data_->qpos[mj_model_->jnt_qposadr[joint_id]];
    joint_vel[i] = mj_data_->qvel[mj_model_->jnt_dofadr[joint_id]];
  }
  tauCmd = tools::pd_control(pTarget, joint_pos, fullPGain, vTarget, joint_vel, fullDGain);
  for (int i = 0; i < actuatorDim_; ++i) mj_data_->ctrl[i] = tauCmd[i];
}

bool Sim2MujocoEnv::moveToDefaultPos() {
  FRC_INFO("[Sim2MujocoEnv.moveToDefaultPos] Moving to default position ...");

  Eigen::Vector3f start_root_xyz(0.0f, 0.0f, cfg_->root_height);
  Eigen::Vector4f start_root_rot(1.0f, 0.0f, 0.0f, 0.0f);
  Eigen::VectorXf target_joint_pos = cfg_->default_angles;

  if (handsDim_ > 0) {
    Eigen::VectorXf hand_pos = Eigen::VectorXf::Zero(handsDim_);
    Eigen::VectorXf extended = tools::concatJointAndHand(target_joint_pos, hand_pos, jointDim_, handsDim_);
    target_joint_pos = extended;
  }

  target_joint_pos = tools::resolveCompatibilityConcat(target_joint_pos, joint_concat_index_);

  if (target_joint_pos.size() != actuatorDim_) {
    throw std::runtime_error("[Sim2MujocoEnv.moveToDefaultPos] Invalid target joint dimension");
  }

  {
    std::lock_guard<std::mutex> stateLock(state_lock_);

    // all joints resume to xml reference pose
    std::copy(mj_model_->qpos0, mj_model_->qpos0 + mj_model_->nq, mj_data_->qpos);

    for (int i = 0; i < 3; ++i) mj_data_->qpos[i]     = start_root_xyz[i];
    for (int i = 0; i < 4; ++i) mj_data_->qpos[3 + i] = start_root_rot[i];

    // Set active actuator
    for (int i = 0; i < actuatorDim_; ++i) {
      const int joint_id = mj_model_->actuator_trnid[2 * i];
      mj_data_->qpos[mj_model_->jnt_qposadr[joint_id]] = target_joint_pos[i];
    }

    std::fill(mj_data_->qvel, mj_data_->qvel + mj_model_->nv, 0.0);
    std::fill(mj_data_->ctrl, mj_data_->ctrl + mj_model_->nu, 0.0);

    // update kinametics
    mj_forward(mj_model_, mj_data_);
  }

  updateRobotState();
  FRC_INFO("[Sim2MujocoEnv.moveToDefaultPos] Default pose initialized.");

  return true;
}

void Sim2MujocoEnv::setHeadless(bool headless) { 
  headless_ = headless; 
}

void Sim2MujocoEnv::stop() {
  BaseEnv::stop();
  if (step_thread_.joinable()) step_thread_.join(); 
}

