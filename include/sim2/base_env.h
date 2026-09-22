// ===== include/sim2/base_env.h =====
#pragma once

#include <atomic>
#include "hardware/listener.h"
#include "types/CustomTypes.h"
#include "utility/data_buffer.h"
#include "types/system_defined.h"
#include "config/BaseRobotConfig.h"
#include "runtime/runtime_status.h"
#include "sim2/base_env_attribute.h"
#include "state_machine/StateMachine.h"
#include "tasks/utils/mocap/MocapMsgSubscriber.h"
#include "sim2/real/hands_backend/hands_backend_registry.h"
#include "sim2/real/head_gimbal_backend/head_gimbal_backend_registry.h"

class BaseEnv : public BaseEnvAttribute{
public:
  BaseEnv(std::shared_ptr<const BaseRobotConfig> cfg, std::shared_ptr<StateMachine> state_machine);
         
  virtual ~BaseEnv() = default;
  virtual void initWorld();
  virtual void stop();
  virtual void setUserInputPtr(std::shared_ptr<Listener> listener) {listenerPtr_ = listener;}

  virtual void run() {}
  virtual bool zeroTorqueState() { return true; }
  virtual bool moveHandsToClosePos() { return true; }
  virtual bool moveToDefaultPos() { return true; }
  virtual bool defaultPosState() { return true; }

  virtual void applyAction(const jointCMD& cmd) = 0;  // 子类实现控制信号的应用（sim/real）
  void parseCMDData(const jointCMD& cmd, bool getHandsData = false);
  virtual bool isRunning() const { return running_.load(); } 
  void warmUpOnce(); 
  void runControlLoop(); // 公共控制主循环（供子类调用）
  void handsControlLoop();
  void headGimbalControlLoop();
  virtual void sendHandsAction() = 0;
  
  // gae mode switch related
  virtual bool checkIsGaeMode() { return true; }

  // runtime status
  void update_runtime_phase(RuntimePhase phase);

protected:
  std::shared_ptr<StateMachine> state_machine_ = nullptr;
  std::shared_ptr<DataBuffer<jointCMD>> jointCMDBufferPtr_;
  std::shared_ptr<DataBuffer<robotStatus>> robotStatusBufferPtr_;
  std::shared_ptr<DataBuffer<CustomTypes::MujocoStateCmd>> mujocoStateCMDBufferPtr_;

  std::atomic_bool running_{true};
  
  // listener related
  std::shared_ptr<Listener> listenerPtr_;

  std::mutex state_lock_;
  std::mutex action_lock_;

  int run_count = 0;
  double run_sum_us = 0;
  double run_sum_sq_us = 0;

  // hands logic
  std::thread hands_thread_;
  std::unique_ptr<BaseHandsBackend> hands_backend_;
  CustomTypes::RobotBackendHands robot_backend_hands_;
  std::unique_ptr<MocapMsgSubscriber> hands_mocap_subscriber_;

  // head gimbal related
  std::thread head_gimbal_thread_;
  std::unique_ptr<BaseHeadGimbalBackend> head_gimbal_backend_;
  CustomTypes::HeadGimbalBackendRawCmd head_gimbal_backend_raw_cmd_;
  std::unique_ptr<MocapMsgSubscriber> head_gimbal_mocap_subscriber_;
};


