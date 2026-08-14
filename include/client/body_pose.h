#pragma once
#include <fstream>
#include <vector>
#include <iostream>
#include <array>
#include <string>

#include <mujoco/mujoco.h>
#include "config/BaseRobotConfig.h"
#include "client/msg/BodyPoseMsg.h"
#include "types/CustomTypes.h"
#include "utility/data_buffer.h"
#include "tasks/utils/mocap/MocapUEMsg.h"
#include "tasks/utils/mocap/MocapUEMsgV2.h"
#include "tasks/utils/mocap/MocapMsgSubscriber.h"

// DDS
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>

// unitree IDL
#include <unitree/idl/hg/IMUState_.hpp>
#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/robot/b2/motion_switcher/motion_switcher_client.hpp>

// wlrobot IDL
#include <wlrobot/idl/hg/IMUState_.hpp>
#include <wlrobot/idl/hg/LowCmd_.hpp>
#include <wlrobot/idl/hg/LowState_.hpp>
#include <wlrobot/idl/hg/Robotstate_.hpp>
#include <wlrobot/idl/hg/RobotstateSwitch_.hpp>

// hands
#include <wlrobot/idl/hg/HandCmd_.hpp>
#include <wlrobot/idl/hg/HandState_.hpp>

#include <wlrobot/idl/hg/BrainCoHandCmd_.hpp>
#include <wlrobot/idl/hg/BrainCoHandState_.hpp>

namespace unitree_pub = unitree::robot;
namespace unitree_hg_idl = unitree_hg::msg::dds_;

namespace agile_idl = agile::msg::dds_;

#include <custom/robot/channel/channel_publisher.hpp>
namespace custom = alan::robot::channel;

// hands inspire
#include "unitree/idl/go2/MotorStates_.hpp"
namespace inspire = unitree_go::msg::dds_;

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
    void initLowStateSub();
    void initHandStateSub();
    void startPubBodyPose();
    MocapUE_Msg getRobot15MocapMsgV1();
    MocapUE_MsgV2 getRobot15MocapMsgV2();
    MocapUE_MsgV2 getRobot23MocapMsgV2();

    static void updateMujocoState(const mjModel* model, mjData* data, const unitree_hg_idl::LowState_& state);
    template <typename MsgType>
    static void fillMocapPose(const mjData* data, MsgType& msg, const Eigen::VectorXi& mocap_indices) {
        for (int i = 0; i < mocap_indices.size(); ++i) {
            const int body_id = mocap_indices[i] + 1;
            const mjtNum* position = data->xpos + 3 * body_id;
            const mjtNum* orientation = data->xquat + 4 * body_id;

            msg.xyz[3 * i + 0] = static_cast<float>(position[0]);
            msg.xyz[3 * i + 1] = static_cast<float>(position[1]);
            msg.xyz[3 * i + 2] = static_cast<float>(position[2]);

            msg.wxyz[4 * i + 0] = static_cast<float>(orientation[0]);
            msg.wxyz[4 * i + 1] = static_cast<float>(orientation[1]);
            msg.wxyz[4 * i + 2] = static_cast<float>(orientation[2]);
            msg.wxyz[4 * i + 3] = static_cast<float>(orientation[3]);
        }
    }
    
    // Hands variable
    HandConfig hand_cfg_;
    RobotConfig robot_cfg_;

 private:  
    void o1LowStateHgHandler(const void *message);
    void LowStateHgHandler(const void *message);
    void pubBodyPose();

    float normalize(float value, float min_val, float max_val);
    float normalizeInverse(float value, float min_val, float max_val);
    void dex3HandStateHandler(const void *message, const int pre_num_dof, const int num_dof);
    void wujiHandStateHandler(const void *message, const int pre_num_dof, const int num_dof);
    void inspireHandStateHandler(const void *message, const int pre_num_dof, const int num_dof);
    void revo2HandStateHandler(const void *message, const int pre_num_dof, const int num_dof);

    void initLogFile();
    void appendData(
        const mjtNum* qpos, int nq,
        const mjtNum* qvel, int nv,
        const mjtNum* qacc,
        const mjtNum* xpos, int nbody,
        const mjtNum* xquat);
    void writeJsonToFile(const std::string& filename) const;
    void fileClear();

    std::shared_ptr<const BaseRobotConfig> cfg_;
    
    // BodyPositions variable
    mjModel* model_;
    mjData* data_;
    char error[1000] = "Could not load model";
    double bodypose_pub_hz_;
    std::unique_ptr<custom::ChannelPublisher<WR_GAE_BodyPose_Msg>> bodypose_publisher_;

    bool is_log_file_ = false;
    std::thread publisher_thread_;
    std::atomic<bool> run_bodypose_pub_{false};
    std::atomic<bool> is_receive_lowstate_{false};
    std::string bodylog_filename_;
    std::vector<std::vector<mjtNum>> qpos_log_;
    std::vector<std::vector<mjtNum>> qvel_log_;
    std::vector<std::vector<mjtNum>> qacc_log_;

    std::vector<std::vector<mjtNum>> xpos_log_;
    std::vector<std::vector<mjtNum>> xquat_log_;

    std::vector<std::vector<mjtNum>> root_qvel_log_;
    std::vector<std::vector<mjtNum>> root_qacc_log_;
    std::vector<std::vector<mjtNum>> root_xpos_log_;
    std::vector<std::vector<float>>  root_quat_log_;

    // LowState variable
    unitree_hg_idl::LowState_ low_state_;
    std::unique_ptr<unitree_pub::ChannelSubscriber<unitree_hg_idl::LowState_>> lowstate_subscriber_g1_;
    std::unique_ptr<unitree_pub::ChannelSubscriber<agile_idl::LowState_>> lowstate_subscriber_o1_;

    // Hands variable
    int handsDim_, left_hand_num_dof_, right_hand_num_dof_;
    CustomTypes::RobotBackendRawHandState raw_hand_state_;
    DataBuffer<CustomTypes::RobotBackendRawHandState> raw_hands_state_buffer_; 
    // dex3
    std::unique_ptr<unitree_pub::ChannelSubscriber<dex3::HandState_>> dex3_leftHandstate_subscriber_;
    std::unique_ptr<unitree_pub::ChannelSubscriber<dex3::HandState_>> dex3_rightHandstate_subscriber_;
    // wuji
    std::unique_ptr<unitree_pub::ChannelSubscriber<wuji::HandState_>> wuji_leftHandstate_subscriber_;
    std::unique_ptr<unitree_pub::ChannelSubscriber<wuji::HandState_>> wuji_rightHandstate_subscriber_;
    // inspire_dfx
    std::unique_ptr<unitree_pub::ChannelSubscriber<inspire::MotorStates_>> inspire_handstate_subscriber_;
    // BrainCo
    std::unique_ptr<unitree_pub::ChannelSubscriber<wuji::BrainCoHandState_>> BrainCo_leftHandstate_subscriber_;
    std::unique_ptr<unitree_pub::ChannelSubscriber<wuji::BrainCoHandState_>> BrainCo_rightHandstate_subscriber_;

    static constexpr float dex3_maxLimits_left[7]  = { 1.05f, 1.05f, 1.75f, 0.f, 0.f, 0.f, 0.f };
    static constexpr float dex3_minLimits_left[7]  = {-1.05f, -0.724f, 0.f, -1.57f, -1.75f, -1.57f, -1.75f};
    static constexpr float dex3_maxLimits_right[7] = { 1.05f, 0.742f, 0.f, 1.57f, 1.75f, 1.57f, 1.75f };
    static constexpr float dex3_minLimits_right[7] = {-1.05f, -1.05f, -1.75f, 0.f, 0.f, 0.f, 0.f };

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
};