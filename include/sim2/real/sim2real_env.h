// ===== include/sim2/real/g1_sim2real_env.h =====
#pragma once
#include "sim2/base_env.h"
#include "sim2/real/robot_backend/robot_backend_registry.h"
#ifdef USE_WEBCTRL
#include "tasks/utils/mocap/WebCmdsMsg.h"
#include "tasks/utils/mocap/SpecCmdsMsg.h"
#endif

class Sim2RealEnv : public BaseEnv {
public:
  Sim2RealEnv(const std::string& net_interface,
            std::shared_ptr<const BaseRobotConfig> cfg,
            const std::string& hands_type,
            std::shared_ptr<StateMachine> state_machine);   

  void initWorld() override;
  void setUserInputPtr(std::shared_ptr<Listener> listener) override; 
  
  void stop() override { running_ = false;}
  void updateRobotState();
  
  void zeroTorqueState() override;
  void moveToDefaultPos() override;
  void moveToCrouch();
  void defaultPosState() override;
  void run() override;
  
  bool isRunning() const override; 
  void applyAction(const jointCMD& cmd) override;  

private:
  std::string net_interface_;
  mutable bool is_crouch = false;
  std::unique_ptr<BaseRobotBackend> robot_backend_;
  CustomTypes::RobotBackendRawState robot_backend_raw_state_;
  CustomTypes::RobotBackendAction   robot_backend_action_;
};
