// ===== include/sim2/base_env.h =====
#pragma once

#include "config/BaseRobotConfig.h"
#include "utility/data_buffer.h"
#include "hardware/listener.h"
#include "types/CustomTypes.h"
#include "state_machine/StateMachine.h"
#include "types/system_defined.h"
#include "sim2/base_env_attribute.h"
#include "tasks/utils/mocap/MocapMsgSubscriber.h"

class BaseEnv : public BaseEnvAttribute{
public:
  BaseEnv(std::shared_ptr<const BaseRobotConfig> cfg,
          std::shared_ptr<StateMachine> state_machine);
         
  virtual ~BaseEnv() = default;
  virtual void initWorld();
  virtual void stop() { running_ = false;}  
  virtual void setHeadless(bool) {}
  virtual void setUserInputPtr(std::shared_ptr<Listener> listener) {listenerPtr_ = listener;}

  virtual void run() {}
  virtual bool zeroTorqueState() { return true; }
  virtual bool moveToDefaultPos() { return true; }
  virtual bool defaultPosState() { return true; }

  virtual void applyAction(const jointCMD& cmd) = 0;  // 子类实现控制信号的应用（sim/real）
  void parseCMDData(const jointCMD& cmd, bool getHandsData = false);
  virtual bool isRunning() const { return running_; } 
  void warmUpOnce(); 
  void runControlLoop(); // 公共控制主循环（供子类调用）

protected:
  std::shared_ptr<StateMachine> state_machine_ = nullptr;
  std::shared_ptr<DataBuffer<jointCMD>> jointCMDBufferPtr_;
  std::shared_ptr<DataBuffer<robotStatus>> robotStatusBufferPtr_;

  bool running_ = true;
  
  // listener related
  std::shared_ptr<Listener> listenerPtr_;

  std::mutex state_lock_;
  std::mutex action_lock_;

  int run_count = 0;
  double run_sum_us = 0;
  double run_sum_sq_us = 0;

  // hands logic
  std::thread hands_thread_;
  std::unique_ptr<MocapMsgSubscriber> mocap_subscriber_;
};
