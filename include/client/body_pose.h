#pragma once
#include <fstream>
#include <vector>
#include <iostream>
#include <array>
#include <string>

#include <mujoco/mujoco.h>
#include "config/BaseRobotConfig.h"
#include "utility/real/unitree_tools.h"
#include "client/msg/BodyPoseMsg.h"
#include "types/CustomTypes.h"
#include "utility/data_buffer.h"

#include <custom/robot/channel/channel_publisher.hpp>  // custom cyclone dds sdk
namespace custom = alan::robot::channel;

class BodyPose {
 public:
    BodyPose(std::shared_ptr<const BaseRobotConfig> cfg);
    ~BodyPose();
    void initHandState();
    
    // Hands variable
    HandConfig hand_cfg_;

 private:  
    std::shared_ptr<const BaseRobotConfig> cfg_;
    
    // BodyPositions variable
    mjModel* model_;
    mjData* data_;
    char error[1000] = "Could not load model";
    double target_fps_;
    std::chrono::steady_clock::time_point last_time_;
    std::unique_ptr<custom::ChannelPublisher<WR_GAE_BodyPose_Msg>> bodypose_publisher_;

    bool is_logfile;
    bool is_first_pub = true;
    std::string bodylog_filename_;
    std::vector<std::vector<mjtNum>> qpos_log_;
    std::vector<std::vector<mjtNum>> qvel_log_;
    std::vector<std::vector<mjtNum>> qacc_log_;

    std::vector<std::vector<mjtNum>> xpos_log_;
    std::vector<std::vector<mjtNum>> xquat_log_;

    std::vector<std::vector<mjtNum>> rootqvel_log_;
    std::vector<std::vector<mjtNum>> rootqacc_log_;
    std::vector<std::vector<mjtNum>> rootxpos_log_;
    std::vector<std::vector<float>>  rootquat_log_;

    // LowState variable
    LowState_ low_state_;
    std::unique_ptr<ChannelSubscriber<LowState_>> lowstate_subscriber_;

    // Hands variable
    int handsDim_, left_hand_num_dof_, right_hand_num_dof_;
    CustomTypes::RobotBackendRawHandState raw_hand_state_;
    DataBuffer<CustomTypes::RobotBackendRawHandState> raw_hands_state_buffer_; 
    std::unique_ptr<ChannelSubscriber<HandState_>> leftHandstate_subscriber_;
    std::unique_ptr<ChannelSubscriber<HandState_>> rightHandstate_subscriber_;

    void appendData(
        const mjtNum* qpos, int nq,
        const mjtNum* qvel, int nv,
        const mjtNum* qacc,
        const mjtNum* xpos, int nbody,
        const mjtNum* xquat,
        const std::array<float, 4>& quaternion_);
    void writeJsonToFile(const std::string& filename) const;
    void fileClear();

    void publisherPose();
    void LowStateHgHandler(const void *message);
    void leftHandStateHandler(const void *message);
    void rightHandStateHandler(const void *message);
};