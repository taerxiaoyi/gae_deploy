#pragma once
#include <chrono>
#include "client/msg/LogGAEMsg.h"
#include "config/BaseRobotConfig.h"

#include <custom/robot/channel/channel_publisher.hpp>
namespace custom = alan::robot::channel;

class LogGAE {
 public:
  LogGAE(std::shared_ptr<const BaseRobotConfig> cfg);
  ~LogGAE();
  void publisher(const std::string& log_info, const int16_t level);

 private:  
    std::chrono::steady_clock::time_point last_pub_time = std::chrono::steady_clock::now();
    std::unique_ptr<custom::ChannelPublisher<WR_GAE_LogGAE_Msg>> log_GAE_publisher_;
};