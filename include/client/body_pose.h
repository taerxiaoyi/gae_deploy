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

// hands dex3
#include <unitree/idl/hg/HandState_.hpp>
namespace dex3 = unitree_hg::msg::dds_;

// hands wuji
#include <wlrobot/idl/hg/HandState_.hpp>
namespace wuji = agile::msg::dds_;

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
    // dex3
    std::unique_ptr<ChannelSubscriber<dex3::HandState_>> dex3_leftHandstate_subscriber_;
    std::unique_ptr<ChannelSubscriber<dex3::HandState_>> dex3_rightHandstate_subscriber_;
    // wuji
    std::unique_ptr<ChannelSubscriber<wuji::HandState_>> wuji_leftHandstate_subscriber_;
    std::unique_ptr<ChannelSubscriber<wuji::HandState_>> wuji_rightHandstate_subscriber_;
    // inspire_dfx
    std::unique_ptr<ChannelSubscriber<MotorStates_>> inspire_handstate_subscriber_;
    // BrainCo
    std::unique_ptr<ChannelSubscriber<BrainCoHandState_>> BrainCo_leftHandstate_subscriber_;
    std::unique_ptr<ChannelSubscriber<BrainCoHandState_>> BrainCo_rightHandstate_subscriber_;

    static constexpr float dex3_maxLimits_left[7]  = { 1.05f, 1.05f, 1.75f, 0.f, 0.f, 0.f, 0.f };
    static constexpr float dex3_minLimits_left[7]  = {-1.05f, -0.724f, 0.f, -1.57f, -1.75f, -1.57f, -1.75f};
    static constexpr float dex3_maxLimits_right[7] = { 1.05f, 0.742f, 0.f, 1.57f, 1.75f, 1.57f, 1.75f };
    static constexpr float dex3_minLimits_right[7] = {-1.05f, -1.05f, -1.75f, 0.f, 0.f, 0.f, 0.f };

    static constexpr float inspire_maxLimits_left[6]  = { 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f };
    static constexpr float inspire_minLimits_left[6]  = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
    static constexpr float inspire_maxLimits_right[6] = { 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f };
    static constexpr float inspire_minLimits_right[6] = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };

    static constexpr float wuji_maxLimits_left[20]  = { 1.6837f,  0.9271f,  1.6719f,  1.6404f,  1.6104f,  0.3889f,  1.6747f,  1.6344f,  1.625f,   0.3959f,
                                                        1.6789f,  1.6558f,  1.6212f,  0.3394f,  1.6631f,  1.6689f,  1.6145f,  0.36f,    1.6195f,  1.6611f};
    static constexpr float wuji_minLimits_left[20]  = {-0.0268f, -0.2206f, -0.5629f, -0.5698f, -0.2826f, -0.3889f, -0.5388f, -0.5944f, -0.2772f, -0.3959f, 
                                                       -0.5444f, -0.5853f, -0.2824f, -0.43f,   -0.5431f, -0.5464f, -0.2847f, -0.4298f, -0.5968f, -0.5766f};

    static constexpr float wuji_maxLimits_right[20] = { 1.6925f,  0.9796f,  1.6443f,  1.6382f,  1.619f,   0.3808f,  1.6535f,  1.6941f,  1.6192f,  0.3381f, 
                                                        1.6325f,  1.6871f,  1.6366f,  0.355f,   1.6425f,  1.6703f,  1.644f,   0.3713f,  1.6713f,  1.664f};                                
    static constexpr float wuji_minLimits_right[20] = {-0.0868f, -0.1793f, -0.591f,  -0.5825f, -0.2857f, -0.4456f, -0.5624f, -0.5495f, -0.2875f, -0.4957f, 
                                                       -0.6078f, -0.56f,   -0.2711f, -0.4504f, -0.5712f, -0.5635f, -0.2629f, -0.4003f, -0.5434f, -0.5824f};

    static constexpr float revo2_maxLimits_left[6]  = { 1000.0f, 1000.0f, 1000.0f, 1000.0f, 1000.f, 1000.0f };
    static constexpr float revo2_minLimits_left[6]  = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
    static constexpr float revo2_maxLimits_right[6] = { 1000.0f, 1000.0f, 1000.0f, 1000.0f, 1000.f, 1000.0f };
    static constexpr float revo2_minLimits_right[6] = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };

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
    void DEX3HandStateHandler(const void *message, const int pre_num_dof, const int num_dof);
    void WujiHandStateHandler(const void *message, const int pre_num_dof, const int num_dof);
    void InspireHandStateHandler(const void *message, const int pre_num_dof, const int num_dof);
    void BrainCoHandStateHandler(const void *message, const int pre_num_dof, const int num_dof);
    float Normalize(float value, float min_val, float max_val);
    float NormalizeInverse(float value, float min_val, float max_val);
};