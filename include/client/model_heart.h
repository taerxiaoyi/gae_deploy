#pragma once
#include <chrono>
#include "client/msg/ModelHeartMsg.h"
#include "config/BaseRobotConfig.h"

#include <custom/robot/channel/channel_publisher.hpp>
namespace custom = alan::robot::channel;

class ModelHeart {
 public:
  ModelHeart(std::shared_ptr<const BaseRobotConfig> cfg);
  ~ModelHeart();
  void publisherLoop();

 private:

  float fps;
  std::thread pub_thread_;
  std::unique_ptr<custom::ChannelPublisher<WR_GAE_ModelHeart_Msg>> model_heart_publisher_;
};