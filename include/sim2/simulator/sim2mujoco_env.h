// ===== include/sim2/simulator/g1_sim2mujoco_env.h =====
#pragma once

#include <cstring>
#include <mutex>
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
  std::thread step_thread_;
  std::mutex hands_mutex_;
};