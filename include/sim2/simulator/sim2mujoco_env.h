// ===== include/sim2/simulator/g1_sim2mujoco_env.h =====
#pragma once

#include <cstring>
#include <mutex>
#include <fstream>
#include <vector>
#include <string>
#include "sim2/base_env.h"
#include "sim2/simulator/base_mujoco.h"

class Sim2MujocoEnv : public BaseEnv, public BaseMujoco{
public:
  Sim2MujocoEnv(std::shared_ptr<const BaseRobotConfig> cfg,
                std::shared_ptr<StateMachine> state_machine);
  void initWorld() override;
  void setHeadless(bool headless) override;
  void run() override;
  void step();
  void integrate();
  void updateRobotState();
  void stop() override;
  bool moveToDefaultPos() override;
  void computeAndApplyActuation() override;
  
  bool isRunning() const override; 
  void applyAction(const jointCMD& cmd) override;  
  void SendHandsAction() override; 
  
private:
  void initTorqueSafety();
  void updateTorqueSafety(const Eigen::VectorXf& tau_cmd);

  void initMujocoJointLogger();
  void writeMujocoJointLog(
    const Eigen::VectorXf& joint_pos,
    const Eigen::VectorXf& joint_vel,
    const Eigen::VectorXf& joint_target_pos,
    const Eigen::VectorXf& tau_cmd_est,
    const Eigen::VectorXf& tau_est
);
  void initMujocoTorqueClip();

  std::thread step_thread_;
  std::mutex hands_mutex_;

  bool torque_safety_initialized_ = false;
  std::ofstream torque_safety_log_;

  Eigen::VectorXf torque_limit_full_;
  Eigen::VectorXf torque_safe_limit_full_;
  Eigen::VectorXf torque_max_abs_;
  Eigen::VectorXi torque_exceed_count_;

  std::vector<bool> torque_safe_in_exceed_;
  std::vector<bool> torque_hard_in_exceed_;

  std::vector<double> torque_safe_enter_time_;
  std::vector<double> torque_hard_enter_time_;

  std::vector<double> torque_safe_last_print_time_;
  std::vector<double> torque_hard_last_print_time_;

  std::vector<float> torque_safe_episode_max_;
  std::vector<float> torque_hard_episode_max_;

  std::vector<std::string> torque_joint_names_full_;

  bool mujoco_joint_logger_initialized_ = false;
  std::ofstream mujoco_joint_log_;
  std::vector<std::string> mujoco_joint_names_;
  bool mujoco_torque_clip_initialized_ = false;
  Eigen::VectorXf torque_clip_limit_full_;
};