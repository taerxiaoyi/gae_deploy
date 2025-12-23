// ===== include/sim2/base_env.h =====
#pragma once

#include "config/BaseRobotConfig.h"
#include "utility/data_buffer.h"
#include "hardware/listener.h"
#include "types/CustomTypes.h"
#include "state_machine/StateMachine.h"
#include "types/system_defined.h"
#include "tasks/utils/mocap/InfInfoMsg.h"
#include "sim2/base_env_attribute.h"
#include <custom/robot/channel/channel_publisher.hpp>
namespace custom = alan::robot::channel;

class BaseEnv : public BaseEnvAttribute{
public:
  BaseEnv(std::shared_ptr<const BaseRobotConfig> cfg,
          const std::string& hands_type,
          std::shared_ptr<StateMachine> state_machine);
         
  virtual ~BaseEnv() = default;
  virtual void initWorld();
  void initState();
  virtual void stop() { running_ = false;}  
  virtual void setHeadless(bool) {}
  virtual void setUserInputPtr(std::shared_ptr<Listener> listener) {listenerPtr_ = listener;}

  virtual void run() {}
  virtual void zeroTorqueState() {}
  virtual void moveToDefaultPos() {}
  virtual void defaultPosState() {}

  virtual void applyAction(const jointCMD& cmd) = 0;  // 子类实现控制信号的应用（sim/real）
  virtual bool isRunning() const { return running_; } // 可被 override
  void warmUpOnce(); 
  void runControlLoop(); // 公共控制主循环（供子类调用）
  void infInfoPublish(const double &latency, const double &stddev);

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
  
  std::unique_ptr<custom::ChannelPublisher<WR_GAE_InfInfo_Msg>> infinfo_publisher_;
};
