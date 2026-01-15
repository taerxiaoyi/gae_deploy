#pragma once
#include <mujoco/mujoco.h>
#include "config/BaseRobotConfig.h"
#include "utility/real/unitree_tools.h"
#include "tasks/utils/mocap/BodyPoseMsg.h"

#include <custom/robot/channel/channel_publisher.hpp>  // custom cyclone dds sdk
namespace custom = alan::robot::channel;

class BodyPose {
 public:
  BodyPose(std::shared_ptr<const BaseRobotConfig> cfg);
  ~BodyPose();
  void LowStateHgHandler(const void *message);
  void publisherPose();

 private:  

    std::shared_ptr<const BaseRobotConfig> cfg_;
    
    // BodyPositions variable
    mjModel* model_;
    mjData* data_;
    char error[1000] = "Could not load model";
    const double target_fps_ = 30.0; // 每秒30帧
    std::chrono::steady_clock::time_point last_time_;
    std::unique_ptr<custom::ChannelPublisher<WR_GAE_BodyPose_Msg>> bodypose_publisher_;

    // LowState variable
    LowState_ low_state_;
    std::unique_ptr<ChannelSubscriber<LowState_>> lowstate_subscriber_;        // subscriber
};