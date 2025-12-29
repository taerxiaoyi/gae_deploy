// sim2/simulator/sim2mujoco_env.cpp
#include "sim2/simulator/sim2mujoco_env.h"

Sim2MujocoEnv::Sim2MujocoEnv(std::shared_ptr<const BaseRobotConfig> cfg,
                             const std::string& hands_type,
                             std::shared_ptr<StateMachine> state_machine)
    :BaseMujoco(),
     BaseEnv(cfg, hands_type, state_machine)
{
  initWorld();
  FRC_INFO("[Sim2MujocoEnv.Const] Sim2MujocoEnv Ready.");
}

void Sim2MujocoEnv::initWorld() {
  BaseEnv::initWorld();
  const std::string& xml_path = (hands_type_ == "dex3") ? cfg_->xml_with_hand_path : cfg_->xml_path;
  BaseMujoco::loadXMLFile(xml_path);
  BaseMujoco::setSimulationTimestep(simulation_dt_);

  bool dimension_mismatch = false;
  std::ostringstream check_log;

  if (gcDim_ != mj_model_->nq) {
    dimension_mismatch = true;
    check_log << "  gcDim_ != nq → " << gcDim_ << " vs " << mj_model_->nq << "\n";
  }
  if (gvDim_ != mj_model_->nv) {
    dimension_mismatch = true;
    check_log << "  gvDim_ != nv → " << gvDim_ << " vs " << mj_model_->nv << "\n";
  }
  if (actuatorDim_ != mj_model_->nu) {
    dimension_mismatch = true;
    check_log << "  actuatorDim_ != nu → " << actuatorDim_ << " vs " << mj_model_->nu << "\n"
              << "  Expected actuatorDim = jointDim + handsDim = "
              << jointDim_ << " + " << handsDim_ << " = " << (jointDim_ + handsDim_) << "\n"
              << "  Please check the <actuator> block in XML.";
  }
  
  if (dimension_mismatch) {
    FRC_ERROR("[Sim2MujocoEnv.initWorld] Model dimension mismatch:\n" << check_log.str());
    throw std::runtime_error("[Sim2MujocoEnv.initWorld] Model dimension mismatch:\n" + check_log.str());
  }
}

void Sim2MujocoEnv::updateRobotState() {
  {
    std::lock_guard<std::mutex> stateLock(state_lock_);
    gc_ = Eigen::Map<Eigen::VectorXd>(mj_data_->qpos, gcDim_).cast<float>();
    gv_ = Eigen::Map<Eigen::VectorXd>(mj_data_->qvel, gvDim_).cast<float>();
    joint_torques_ = Eigen::Map<Eigen::VectorXd>(mj_data_->ctrl, actuatorDim_).cast<float>();
  }

  if (robotStatusBufferPtr_) {
    robotStatus status;
    memcpy(status.data.position, gc_.data(), gcDim_ * sizeof(float));
    memcpy(status.data.velocity, gv_.data(), gvDim_ * sizeof(float));
    memcpy(status.data.jointTorques, joint_torques_.data(), actuatorDim_ * sizeof(float));
    status.data.timestamp = static_cast<float>(mj_data_->time);
    robotStatusBufferPtr_->SetData(status);
  }
}

bool Sim2MujocoEnv::isRunning() const {
  return running_ && (headless_ || BaseMujoco::isViewerRunning());
}

void Sim2MujocoEnv::applyAction(const jointCMD& cmd) {
  memcpy(pTarget.data(), cmd.data.position, sizeof(float) * actuatorDim_);
  memcpy(vTarget.data(), cmd.data.velocity, sizeof(float) * actuatorDim_);
  // memcpy(jointPGain.data(), cmd.data.kp, sizeof(float) * actuatorDim_);
  // memcpy(jointDGain.data(), cmd.data.kd, sizeof(float) * actuatorDim_);
  // kp and kd need to rethink how to sync
}

void Sim2MujocoEnv::step() {
  BaseEnv::runControlLoop();
}

void Sim2MujocoEnv::run() {
  BaseMujoco::launchViewer();
  step_thread_ = std::thread(&Sim2MujocoEnv::step, this);
  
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
  Eigen::VectorXf joint_pos = Eigen::Map<Eigen::VectorXd>(mj_data_->qpos + 7, actuatorDim_).cast<float>();
  Eigen::VectorXf joint_vel = Eigen::Map<Eigen::VectorXd>(mj_data_->qvel + 6, actuatorDim_).cast<float>();
  tauCmd = tools::pd_control(pTarget, joint_pos, jointPGain, vTarget, joint_vel, jointDGain);
  for (int i = 0; i < actuatorDim_; ++i) mj_data_->ctrl[i] = tauCmd[i];
}

bool Sim2MujocoEnv::moveToDefaultPos() {
  FRC_INFO("[Sim2MujocoEnv.moveToDefaultPos] Moving to default position ...");

  Eigen::Vector3f start_root_xyz(0.0f, 0.0f, 0.8f);
  Eigen::Vector4f start_root_rot(1.0f, 0.0f, 0.0f, 0.0f);
  Eigen::VectorXf target_joint_pos = cfg_->default_angles;

  if (handsDim_ > 0) {
    Eigen::VectorXf hand_vec = Eigen::VectorXf::Zero(handsDim_);
    Eigen::VectorXf extended(target_joint_pos.size() + hand_vec.size());
    extended << target_joint_pos, hand_vec;
    target_joint_pos = extended;
  }

  // resolveCompatibilityConcat
  target_joint_pos = tools::resolveCompatibilityConcat(target_joint_pos, joint_concat_index_);
  
  {  
    std::lock_guard<std::mutex> stateLock(state_lock_); 
    mj_step1(mj_model_, mj_data_); // step1: 更新状态，获得最新 qpos/qvel/contact 等
  }
  {
    // set qpos = [start_root_xyz(3) + start_root_rot(4) + target_joint_pos(n)]
    for (int i = 0; i < 3; ++i) mj_data_->qpos[i] = double(start_root_xyz[i]);
    for (int i = 0; i < 4; ++i) mj_data_->qpos[3 + i] = double(start_root_rot[i]);
    for (int i = 0; i < actuatorDim_; ++i) mj_data_->qpos[7 + i] = double(target_joint_pos[i]);

    std::fill(mj_data_->qvel, mj_data_->qvel + gvDim_, 0.0);
    std::fill(mj_data_->ctrl, mj_data_->ctrl + actuatorDim_, 0.0);
  }
  {
    std::lock_guard<std::mutex> stateLock(state_lock_);  
    mj_step2(mj_model_, mj_data_);  // step2: 推进仿真
  }

  updateRobotState();
  FRC_INFO("[Sim2MujocoEnv.moveToDefaultPos] Default pose initialized.");

  return true;
}

void Sim2MujocoEnv::setHeadless(bool headless) { 
  headless_ = headless; 
}

void Sim2MujocoEnv::stop() {
  running_ = false;
  if (step_thread_.joinable()) {
    step_thread_.join(); 
  }
}

