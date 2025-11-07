#pragma once
#include <mujoco/mujoco.h>
#include "config/BaseRobotConfig.h"
#include "utility/real/unitree_tools.h"                 // unitree related
#include <wlrobot/robot/channel/channel_publisher.hpp>  // custom cyclone dds sdk
#include "tasks/utils/mocap/BodyPositionsMsg.h"

namespace custom = wlrobot::robot::channel;

class BodyPos {
 public:
  BodyPos(std::shared_ptr<const BaseRobotConfig> cfg);
  ~BodyPos();
  void LowStateHgHandler(const void *message);
  void publisherG1Pos();

 private:  

    std::shared_ptr<const BaseRobotConfig> cfg_;
    
    // BodyPositions variable
    mjModel* model_;
    mjData* data_;
    char error[1000] = "Could not load model";
    BodyPositions_Msg bodypoints_msg_;
    std::unique_ptr<custom::ChannelPublisher<BodyPositions_Msg>> bodypos_publisher_;

    // LowState variable
    LowState_ low_state_;
    std::unique_ptr<ChannelSubscriber<LowState_>> lowstate_subscriber_;        // subscriber

    // unitree sdk
    uint8_t mode_machine_;

    // check connection
    std::chrono::steady_clock::time_point last_msg_time_{std::chrono::steady_clock::now()};
};