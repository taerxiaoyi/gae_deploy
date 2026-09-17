#pragma once
#include <chrono>
#include "client/msg/GAERobotStatusMsg.h"
#include "config/BaseRobotConfig.h"

#include <custom/robot/channel/channel_publisher.hpp>
namespace custom = alan::robot::channel;

class GAERobotStatus {
 public:
  GAERobotStatus(std::shared_ptr<const BaseRobotConfig> cfg, WR_GAE_GAERobotStatus_Msg& status_msg);
  ~GAERobotStatus();
  void publisherLoop();

 private:

  float fps;
  bool is_run_ = true;
  WR_GAE_GAERobotStatus_Msg& status_msg_;
  std::thread pub_thread_;
  std::unique_ptr<custom::ChannelPublisher<WR_GAE_GAERobotStatus_Msg>> pub_;
};