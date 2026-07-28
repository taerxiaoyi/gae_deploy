// sim2/simulator/sim2mujoco_env.cpp
#include "sim2/simulator/sim2mujoco_env.h"

#include <iomanip>
#include <cmath>
#include <algorithm>
#include <limits>

Sim2MujocoEnv::Sim2MujocoEnv(std::shared_ptr<const BaseRobotConfig> cfg,
                             std::shared_ptr<StateMachine> state_machine)
    :BaseMujoco(),
     BaseEnv(cfg, state_machine)
{
  initWorld();
  FRC_INFO("[Sim2MujocoEnv.Const] Sim2MujocoEnv Ready.");
}

void Sim2MujocoEnv::initWorld() {
  BaseEnv::initWorld();
  BaseMujoco::loadXMLFile(cfg_->getXMLPath(hands_type_));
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

void Sim2MujocoEnv::SendHandsAction(){
  std::lock_guard<std::mutex> lock(hands_mutex_);
  for (int i = 0; i < handsDim_; ++i) handsPTarget[i] = robot_backend_hands_.joint_pos[i];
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

void Sim2MujocoEnv::initTorqueSafety() {
  if (torque_safety_initialized_) return;

  if (cfg_->torque_limit.size() != jointDim_) {
    FRC_ERROR("[TorqueSafety] torque_limit size mismatch. expected="
              << jointDim_ << " actual=" << cfg_->torque_limit.size());
    throw std::runtime_error("[TorqueSafety] torque_limit size mismatch");
  }

  if (cfg_->safe_ratio.size() != jointDim_) {
    FRC_ERROR("[TorqueSafety] safe_ratio size mismatch. expected="
              << jointDim_ << " actual=" << cfg_->safe_ratio.size());
    throw std::runtime_error("[TorqueSafety] safe_ratio size mismatch");
  }

  if (cfg_->torque_safe_limit.size() != jointDim_) {
    FRC_ERROR("[TorqueSafety] torque_safe_limit size mismatch. expected="
              << jointDim_ << " actual=" << cfg_->torque_safe_limit.size());
    throw std::runtime_error("[TorqueSafety] torque_safe_limit size mismatch");
  }

  Eigen::VectorXf raw_limit(actuatorDim_);
  Eigen::VectorXf raw_safe_limit(actuatorDim_);

  raw_limit.setConstant(std::numeric_limits<float>::infinity());
  raw_safe_limit.setConstant(std::numeric_limits<float>::infinity());

  raw_limit.head(jointDim_) = cfg_->torque_limit;
  raw_safe_limit.head(jointDim_) = cfg_->torque_safe_limit;

  // Same as fullPGain/fullDGain: convert config order to MuJoCo actuator/control order.
  torque_limit_full_ = tools::resolveCompatibilityConcat(raw_limit, joint_concat_index_);
  torque_safe_limit_full_ = tools::resolveCompatibilityConcat(raw_safe_limit, joint_concat_index_);

  torque_max_abs_ = Eigen::VectorXf::Zero(actuatorDim_);
  torque_exceed_count_ = Eigen::VectorXi::Zero(actuatorDim_);

  torque_safe_in_exceed_.assign(actuatorDim_, false);
  torque_hard_in_exceed_.assign(actuatorDim_, false);

  torque_safe_enter_time_.assign(actuatorDim_, 0.0);
  torque_hard_enter_time_.assign(actuatorDim_, 0.0);

  torque_safe_last_print_time_.assign(actuatorDim_, -1e9);
  torque_hard_last_print_time_.assign(actuatorDim_, -1e9);

  torque_safe_episode_max_.assign(actuatorDim_, 0.0f);
  torque_hard_episode_max_.assign(actuatorDim_, 0.0f);

  std::vector<std::string> raw_names;
  raw_names.reserve(actuatorDim_);

  if (static_cast<int>(cfg_->env_joint_names.size()) == jointDim_) {
    raw_names.insert(raw_names.end(), cfg_->env_joint_names.begin(), cfg_->env_joint_names.end());
  } else {
    for (int i = 0; i < jointDim_; ++i) {
      raw_names.push_back("joint_" + std::to_string(i));
    }
  }

  for (int i = 0; i < handsDim_; ++i) {
    raw_names.push_back("hand_" + std::to_string(i));
  }

  torque_joint_names_full_.resize(actuatorDim_);
  for (int i = 0; i < actuatorDim_; ++i) {
    int raw_idx = joint_concat_index_[i];
    if (raw_idx >= 0 && raw_idx < static_cast<int>(raw_names.size())) {
      torque_joint_names_full_[i] = raw_names[raw_idx];
    } else {
      torque_joint_names_full_[i] = "actuator_" + std::to_string(i);
    }
  }

  std::string log_file = "torque_safety_log.csv";
  if (!cfg_->log_path.empty()) {
    log_file = cfg_->log_path + "/torque_safety_log.csv";
  }

  torque_safety_log_.open(log_file, std::ios::out);
  if (!torque_safety_log_.is_open()) {
    FRC_ERROR("[TorqueSafety] Failed to open log file: " << log_file);
    throw std::runtime_error("[TorqueSafety] failed to open torque safety log");
  }

  torque_safety_log_ << "time";
  for (int i = 0; i < actuatorDim_; ++i) {
    torque_safety_log_ << "," << torque_joint_names_full_[i] << "_tau";
  }
  for (int i = 0; i < actuatorDim_; ++i) {
    torque_safety_log_ << "," << torque_joint_names_full_[i] << "_ratio_to_safe";
  }
  torque_safety_log_ << "\n";

  FRC_INFO("[TorqueSafety] Initialized. log_file=" << log_file);
  FRC_INFO("[TorqueSafety] jointDim=" << jointDim_
           << " handsDim=" << handsDim_
           << " actuatorDim=" << actuatorDim_);

  for (int i = 0; i < actuatorDim_; ++i) {
    FRC_INFO("[TorqueSafety] idx=" << i
             << " joint=" << torque_joint_names_full_[i]
             << " hard_limit=" << torque_limit_full_[i]
             << " safe_limit=" << torque_safe_limit_full_[i]);
  }

  torque_safety_initialized_ = true;
}

void Sim2MujocoEnv::updateTorqueSafety(const Eigen::VectorXf& tau_cmd) {
  initTorqueSafety();

  torque_safety_log_ << std::fixed << std::setprecision(6) << mj_data_->time;

  for (int i = 0; i < actuatorDim_; ++i) {
    torque_safety_log_ << "," << tau_cmd[i];
  }

  for (int i = 0; i < actuatorDim_; ++i) {
    float safe_for_ratio = std::max(torque_safe_limit_full_[i], 1e-6f);
    float ratio = std::abs(tau_cmd[i]) / safe_for_ratio;
    torque_safety_log_ << "," << ratio;
  }

  torque_safety_log_ << "\n";

  for (int i = 0; i < actuatorDim_; ++i) {
    float tau = tau_cmd[i];
    float abs_tau = std::abs(tau);
    float safe = torque_safe_limit_full_[i];
    float hard = torque_limit_full_[i];

    torque_max_abs_[i] = std::max(torque_max_abs_[i], abs_tau);

    if (!torque_safe_in_exceed_[i]) {
      if (abs_tau > safe) {
        torque_safe_in_exceed_[i] = true;
        torque_safe_enter_time_[i] = mj_data_->time;
        torque_safe_last_print_time_[i] = mj_data_->time;
        torque_safe_episode_max_[i] = abs_tau;

        FRC_WARN("[TorqueSafety] ENTER SAFE EXCEED"
                 << " time=" << mj_data_->time
                 << " idx=" << i
                 << " joint=" << torque_joint_names_full_[i]
                 << " tau=" << tau
                 << " abs_tau=" << abs_tau
                 << " safe_limit=" << safe
                 << " hard_limit=" << hard
                 << " ratio_to_safe=" << abs_tau / std::max(safe, 1e-6f));
      }
    } else {
      torque_safe_episode_max_[i] = std::max(torque_safe_episode_max_[i], abs_tau);

      if (abs_tau > safe && mj_data_->time - torque_safe_last_print_time_[i] >= 1.0) {
        double duration = mj_data_->time - torque_safe_enter_time_[i];

        FRC_WARN("[TorqueSafety] ACTIVE SAFE EXCEED"
                 << " time=" << mj_data_->time
                 << " idx=" << i
                 << " joint=" << torque_joint_names_full_[i]
                 << " duration=" << duration
                 << " tau=" << tau
                 << " abs_tau=" << abs_tau
                 << " max_abs_tau=" << torque_safe_episode_max_[i]
                 << " safe_limit=" << safe
                 << " hard_limit=" << hard
                 << " ratio_to_safe=" << abs_tau / std::max(safe, 1e-6f));

        torque_safe_last_print_time_[i] = mj_data_->time;
      }

      if (abs_tau < safe * 0.9f) {
        double duration = mj_data_->time - torque_safe_enter_time_[i];

        FRC_INFO("[TorqueSafety] EXIT SAFE EXCEED"
                 << " time=" << mj_data_->time
                 << " idx=" << i
                 << " joint=" << torque_joint_names_full_[i]
                 << " duration=" << duration
                 << " max_abs_tau=" << torque_safe_episode_max_[i]
                 << " safe_limit=" << safe
                 << " hard_limit=" << hard);

        torque_safe_in_exceed_[i] = false;
        torque_safe_enter_time_[i] = 0.0;
        torque_safe_last_print_time_[i] = -1e9;
        torque_safe_episode_max_[i] = 0.0f;
      }
    }

    if (!torque_hard_in_exceed_[i]) {
      if (abs_tau > hard) {
        torque_hard_in_exceed_[i] = true;
        torque_hard_enter_time_[i] = mj_data_->time;
        torque_hard_last_print_time_[i] = mj_data_->time;
        torque_hard_episode_max_[i] = abs_tau;

        FRC_ERROR("[TorqueSafety] ENTER HARD EXCEED"
                  << " time=" << mj_data_->time
                  << " idx=" << i
                  << " joint=" << torque_joint_names_full_[i]
                  << " tau=" << tau
                  << " abs_tau=" << abs_tau
                  << " hard_limit=" << hard
                  << " safe_limit=" << safe
                  << " ratio_to_hard=" << abs_tau / std::max(hard, 1e-6f));
      }
    } else {
      torque_hard_episode_max_[i] = std::max(torque_hard_episode_max_[i], abs_tau);

      if (abs_tau > hard && mj_data_->time - torque_hard_last_print_time_[i] >= 1.0) {
        double duration = mj_data_->time - torque_hard_enter_time_[i];

        FRC_ERROR("[TorqueSafety] ACTIVE HARD EXCEED"
                  << " time=" << mj_data_->time
                  << " idx=" << i
                  << " joint=" << torque_joint_names_full_[i]
                  << " duration=" << duration
                  << " tau=" << tau
                  << " abs_tau=" << abs_tau
                  << " max_abs_tau=" << torque_hard_episode_max_[i]
                  << " hard_limit=" << hard
                  << " safe_limit=" << safe
                  << " ratio_to_hard=" << abs_tau / std::max(hard, 1e-6f));

        torque_hard_last_print_time_[i] = mj_data_->time;
      }

      if (abs_tau < hard * 0.9f) {
        double duration = mj_data_->time - torque_hard_enter_time_[i];

        FRC_INFO("[TorqueSafety] EXIT HARD EXCEED"
                 << " time=" << mj_data_->time
                 << " idx=" << i
                 << " joint=" << torque_joint_names_full_[i]
                 << " duration=" << duration
                 << " max_abs_tau=" << torque_hard_episode_max_[i]
                 << " hard_limit=" << hard
                 << " safe_limit=" << safe);

        torque_hard_in_exceed_[i] = false;
        torque_hard_enter_time_[i] = 0.0;
        torque_hard_last_print_time_[i] = -1e9;
        torque_hard_episode_max_[i] = 0.0f;
      }
    }
  }

  static int flush_counter = 0;
  flush_counter++;
  if (flush_counter >= 500) {
    torque_safety_log_.flush();
    flush_counter = 0;
  }
}

void Sim2MujocoEnv::initMujocoJointLogger() {
  if (mujoco_joint_logger_initialized_) return;

  mujoco_joint_names_.clear();

  if (static_cast<int>(cfg_->env_joint_names.size()) == jointDim_) {
    mujoco_joint_names_ = cfg_->env_joint_names;
  } else {
    for (int i = 0; i < jointDim_; ++i) {
      mujoco_joint_names_.push_back("joint_" + std::to_string(i));
    }
  }

  std::string str = state_machine_->tasks_[state_machine_->current_task_]->task_cfg_->task_node_["base_dir_path"].as<std::string>();
  size_t pos = str.find_last_of('/');
  std::string last = (pos == std::string::npos) ? str : str.substr(pos + 1);

  std::string log_file = last + "_joint_log.csv";
  if (!cfg_->log_path.empty()) {
    log_file = cfg_->log_path + "/" + last + "_joint_log.csv";
  }

  mujoco_joint_log_.open(log_file, std::ios::out);

  if (!mujoco_joint_log_.is_open()) {
    mujoco_joint_logger_initialized_ = false;
    return;
  }

  mujoco_joint_log_ << "time";

  for (int i = 0; i < jointDim_; ++i) {
    const std::string& name = mujoco_joint_names_[i];

    mujoco_joint_log_
        << "," << name << "_q"
        << "," << name << "_dq"
        << "," << name << "_q_target"
        << "," << name << "_tau_cmd_est"
        << "," << name << "_tau_est";
  }

  mujoco_joint_log_ << "\n";

  mujoco_joint_logger_initialized_ = true;
}

void Sim2MujocoEnv::writeMujocoJointLog(
    const Eigen::VectorXf& joint_pos,
    const Eigen::VectorXf& joint_vel,
    const Eigen::VectorXf& joint_target_pos,
    const Eigen::VectorXf& tau_cmd_est,
    const Eigen::VectorXf& tau_est
) {
  initMujocoJointLogger();

  if (!mujoco_joint_logger_initialized_ || !mujoco_joint_log_.is_open()) {
    return;
  }

  mujoco_joint_log_ << std::fixed << std::setprecision(6) << mj_data_->time;

  for (int i = 0; i < jointDim_; ++i) {
    mujoco_joint_log_
        << "," << joint_pos[i]
        << "," << joint_vel[i]
        << "," << joint_target_pos[i]
        << "," << tau_cmd_est[i]
        << "," << tau_est[i];
  }

  mujoco_joint_log_ << "\n";

  static int flush_counter = 0;
  flush_counter++;
  if (flush_counter >= 500) {
    mujoco_joint_log_.flush();
    flush_counter = 0;
  }
}

void Sim2MujocoEnv::initMujocoTorqueClip() {
  if (mujoco_torque_clip_initialized_) return;

  if (cfg_->torque_clip_limit.size() != jointDim_) {
    FRC_ERROR("[Sim2MujocoEnv.initMujocoTorqueClip] torque_clip_limit size mismatch. expected="
              << jointDim_ << " actual=" << cfg_->torque_clip_limit.size());
    throw std::runtime_error("[Sim2MujocoEnv.initMujocoTorqueClip] torque_clip_limit size mismatch");
  }

  Eigen::VectorXf raw_clip_limit(actuatorDim_);
  raw_clip_limit.setConstant(std::numeric_limits<float>::infinity());

  // cfg_->torque_clip_limit 是 env_joint_names 顺序，只包含机器人本体关节。
  // hands 不做 clip，所以 hands 部分保持 infinity。
  raw_clip_limit.head(jointDim_) = cfg_->torque_clip_limit;

  // 转成 MuJoCo actuator/control 顺序，保证和 tauCmd / mj_data_->ctrl 对齐。
  torque_clip_limit_full_ = tools::resolveCompatibilityConcat(raw_clip_limit, joint_concat_index_);

  mujoco_torque_clip_initialized_ = true;
}

void Sim2MujocoEnv::computeAndApplyActuation(){
  std::lock_guard<std::mutex> actionLock(action_lock_);

  initMujocoTorqueClip();

  // MuJoCo qpos/qvel 里的关节部分。
  // 这里是 MuJoCo actuator/control 顺序，不一定等于 env_joint_names 顺序。
  Eigen::VectorXf joint_pos_full =
      Eigen::Map<Eigen::VectorXd>(mj_data_->qpos + 7, actuatorDim_).cast<float>();

  Eigen::VectorXf joint_vel_full =
      Eigen::Map<Eigen::VectorXd>(mj_data_->qvel + 6, actuatorDim_).cast<float>();

  // tauCmd 是 clip 前的 PD 原始力矩。
  // 顺序是 MuJoCo actuator/control 顺序。
  tauCmd = tools::pd_control(
      pTarget,
      joint_pos_full,
      fullPGain,
      vTarget,
      joint_vel_full,
      fullDGain
  );

  // 如果你还想保留旧的安全监控，可以打开这一行。
  // 注意：它检查的是 clip 前的 tauCmd。
  // updateTorqueSafety(tauCmd);

  // tau_applied_full 是 clip 后实际写入 MuJoCo ctrl 的力矩。
  Eigen::VectorXf tau_applied_full = tauCmd;

  for (int i = 0; i < actuatorDim_; ++i) {
    const float limit = torque_clip_limit_full_[i];

    if (std::isfinite(limit)) {
      tau_applied_full[i] = std::clamp(tauCmd[i], -limit, limit);
    }

    mj_data_->ctrl[i] = tau_applied_full[i];
  }

  // 转回 env_joint_names / kps / kds / default_joint_pos 的本体关节顺序。
  // split 后 first 是机器人本体关节，second 是 hands。
  auto joint_pos_split = tools::resolveCompatibilitySplit(joint_pos_full, joint_split_index_);
  auto joint_vel_split = tools::resolveCompatibilitySplit(joint_vel_full, joint_split_index_);
  auto target_pos_split = tools::resolveCompatibilitySplit(pTarget, joint_split_index_);
  auto tau_cmd_split   = tools::resolveCompatibilitySplit(tauCmd, joint_split_index_);
  auto tau_est_split   = tools::resolveCompatibilitySplit(tau_applied_full, joint_split_index_);

  const Eigen::VectorXf& joint_pos_log = joint_pos_split.first;
  const Eigen::VectorXf& joint_vel_log = joint_vel_split.first;
  const Eigen::VectorXf& joint_target_pos_log = target_pos_split.first;
  const Eigen::VectorXf& tau_cmd_log   = tau_cmd_split.first;
  const Eigen::VectorXf& tau_est_log   = tau_est_split.first;

  // 写和 sim2real 一样格式的 CSV。
  // tau_cmd_est: clip 前 PD 力矩
  // tau_est: clip 后实际写入 MuJoCo ctrl 的力矩
  writeMujocoJointLog(
      joint_pos_log,
      joint_vel_log,
      joint_target_pos_log,
      tau_cmd_log,
      tau_est_log
  );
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
  BaseEnv::stop();
  if (step_thread_.joinable()) step_thread_.join(); 
}
