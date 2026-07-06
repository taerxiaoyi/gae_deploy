// ===== include/sim2/real/g1_sim2real_env.h =====
#pragma once
#include <fstream>
#include <chrono>
#include <vector>
#include <string>
#include <iomanip>
#include <algorithm>
#include <iostream>
using namespace std;

#include "sim2/base_env.h"
#include "sim2/real/robot_backend/robot_backend_registry.h"
#ifdef USE_WEBCTRL
#include "client/msg/WebCmdsMsg.h"
#include "client/msg/SpecCmdsMsg.h"
#include "client/model_heart.h"
#endif

class Sim2RealEnv : public BaseEnv {
public:
  Sim2RealEnv(const std::string& net_interface,
            std::shared_ptr<const BaseRobotConfig> cfg,
            std::shared_ptr<StateMachine> state_machine);   

  void initWorld() override;
  void setUserInputPtr(std::shared_ptr<Listener> listener) override; 
  
  void updateRobotState();
  
  bool zeroTorqueState() override;
  bool moveHandsToClosePos() override;
  bool moveToDefaultPos() override;
  bool defaultPosState() override;
  void run() override;
  void moveToCrouch();
  void moveToZero();

  bool isRunning() const override; 
  void applyAction(const jointCMD& cmd) override;  
  void SendHandsAction() override; 
  
private:
  void initRealJointLogger();
  void writeRealJointLog(const Eigen::VectorXf& tau_cmd_est);

  std::string net_interface_;
  mutable bool is_crouch = false;
  mutable bool is_zero = false;
  mutable bool is_zero_state = false;
  std::unique_ptr<BaseRobotBackend> robot_backend_;
  CustomTypes::RobotBackendRawState robot_backend_raw_state_;
  CustomTypes::RobotBackendAction   robot_backend_action_;

  bool real_joint_logger_initialized_ = false;
  std::ofstream real_joint_log_;
  std::chrono::steady_clock::time_point real_joint_log_start_time_;
  std::vector<std::string> real_joint_names_;

#ifdef USE_WEBCTRL
  std::unique_ptr<ModelHeart> model_heart_;
#endif
};
