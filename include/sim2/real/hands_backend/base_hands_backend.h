#pragma once

#include "types/CustomTypes.h"
#include "utility/data_buffer.h"
#include "sim2/base_hands_attribute.h"
#include "tasks/utils/mocap/MocapUEHandData.h"
#include "tasks/utils/mocap/CollectionHandsFrame.h"
#include <custom/robot/channel/channel_publisher.hpp>
namespace custom = alan::robot::channel;

enum class CustomHandsActionType {
    Open,
    CloseFingers,
    CloseHands,
    GripHands
};

struct HandsActionSet {
    const float* left;
    const float* right;
};

struct HandsActionTable {
    HandsActionSet open[2];
    HandsActionSet close_fingers[2];
    HandsActionSet close_hands[2];
    HandsActionSet grip_hands[2];
};

class BaseHandsBackend : public BaseHandsAttribute{
public:
    BaseHandsBackend(std::shared_ptr<const BaseRobotConfig> cfg);
    virtual ~BaseHandsBackend() = default;
    void getHandsLimits(const float*& min_left, const float*& max_left, const float*& min_right, const float*& max_right) const;
    void getCommonHandsLimits(const float*& min_left, const float*& max_left, const float*& min_right, const float*& max_right) const;
    void getRealHandsLimits(const float*& min_left, const float*& max_left, const float*& min_right, const float*& max_right) const;
    void processHandsAction(CustomTypes::RobotBackendHands& hands);

    void setHandSelection(const std::string& hand_selection);
    void getMocapOpenHandsAction(CustomTypes::RobotBackendHands& hands);
    void getMocapCloseFingersAction(CustomTypes::RobotBackendHands& hands);
    void getMocapCloseHandsAction(CustomTypes::RobotBackendHands& hands);
    void getMocapGripHandsAction(CustomTypes::RobotBackendHands& hands);

private:
    void initHandsGripAction();
    void getHandsActionPrt(CustomHandsActionType type, const float*& L, const float*& R);
    void applyHandsAction(CustomTypes::RobotBackendHands& hands, const float*& L, const float*& R);
    void setMocapHandsAction(CustomTypes::RobotBackendHands& hands, CustomHandsActionType type);

public: 
    void initHandState();
    virtual void initHandsChannel() = 0;
    virtual void initHandsCMDChannel() = 0;
    virtual void initHandStateChannel() = 0;
    virtual bool getRawHandState(CustomTypes::RobotBackendRawHandState& out);
    virtual void sendHandCmd(const CustomTypes::RobotBackendHands& hands) = 0;
    virtual void stopHandsMotors() {};
    
    void initCollectionHandsFramePublisher();
    void publishCollectionHandsFrame(const CustomTypes::RobotBackendHands& hands);

    // for simulate hands
    virtual void initSimulateChannel() {};
    virtual bool getRawHandAction(CustomTypes::RobotBackendHands& out);
    virtual void publishHandstate(const CustomTypes::RobotBackendRawHandState& raw_hand_state) = 0;

protected:
    void parseHandsCMD(const CustomTypes::RobotBackendHands& hands);
    
protected:
    Eigen::VectorXf left_hand_pos_, right_hand_pos_;
    Eigen::VectorXf left_hand_vel_, right_hand_vel_;
    Eigen::VectorXf left_hand_pGain_, right_hand_pGain_;
    Eigen::VectorXf left_hand_dGain_, right_hand_dGain_;

    DataBuffer<CustomTypes::RobotBackendRawHandState> raw_hands_state_buffer_;  // interface with hands related
    CustomTypes::RobotBackendRawHandState raw_hand_state_;

    DataBuffer<CustomTypes::RobotBackendHands> raw_left_hand_action_buffer_;  // interface with simulate hands
    DataBuffer<CustomTypes::RobotBackendHands> raw_right_hand_action_buffer_;  // interface with simulate hands

private:
    std::string hand_selection_ = "both";
    MocapUEHandData_Msg hands_state_msg_{0};
    MocapUEHandData_Msg hands_cmd_msg_{0};
    int64_t frame_id = 0;
    CollectionHandsFrame_Msg collection_hands_frame_msg_{0};
    std::unique_ptr<custom::ChannelPublisher<MocapUEHandData_Msg>> hands_state_publisher_; 
    std::unique_ptr<custom::ChannelPublisher<MocapUEHandData_Msg>> hands_cmd_publisher_; 
    std::unique_ptr<custom::ChannelPublisher<CollectionHandsFrame_Msg>> collection_hands_frame_publisher_; 

protected:
    static constexpr float common_maxLimits_left[6]  = { 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f };
    static constexpr float common_minLimits_left[6]  = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
    static constexpr float common_maxLimits_right[6] = { 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f };
    static constexpr float common_minLimits_right[6] = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };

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

protected:
    std::unordered_map<std::string, HandsActionTable> hands_action_table_;
    float dex3_open_hands_left[7]     = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
    float dex3_open_hands_right[7]    = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
    float dex3_grip_hands_left[7]     = { 0.0f };
    float dex3_grip_hands_right[7]    = { 0.0f };
    float dex3_close_fingers_left[7]  = { 0.0f, 0.0f, 0.0f, -1.5708f, -1.7453f, -1.5708f, -1.7453f };
    float dex3_close_fingers_right[7] = { 0.0f, 0.0f, 0.0f, 1.5708f, 1.7453f, 1.5708f, 1.7453f };
    float dex3_close_hands_left[7]    = { 0.0f, 1.0472f, 1.3962f, -1.5708f, -1.7453f, -1.5708f, -1.7453f };
    float dex3_close_hands_right[7]   = { 0.0f, -1.0472f, -1.3962f, 1.5708f, 1.7453f, 1.5708f, 1.7453f };

    float dex3_open_hands_left_normalize[7]     = { 0.5f, 0.3684f, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f };
    float dex3_open_hands_right_normalize[7]    = { 0.5f, 0.6316f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f };
    float dex3_grip_hands_left_normalize[7]     = { 0.0f };
    float dex3_grip_hands_right_normalize[7]    = { 0.0f };
    float dex3_close_fingers_left_normalize[7]  = { 0.5f, 0.3684f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
    float dex3_close_fingers_right_normalize[7] = { 0.5f, 0.6316f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f };
    float dex3_close_hands_left_normalize[7]    = { 0.5f, 1.0f, 0.8f, 0.0f, 0.0f, 0.0f, 0.0f };
    float dex3_close_hands_right_normalize[7]   = { 0.5f, 0.0f, 0.2f, 1.0f, 1.0f, 1.0f, 1.0f };

    float revo2_open_hands_left[6]      = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
    float revo2_open_hands_right[6]     = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
    float revo2_grip_hands_left[6]      = { 0.0f };
    float revo2_grip_hands_right[6]     = { 0.0f };
    float revo2_close_fingers_left[6]   = { 0.0f, 0.0f, 1000.0f, 1000.0f, 1000.0f, 1000.0f };
    float revo2_close_fingers_right[6]  = { 0.0f, 0.0f, 1000.0f, 1000.0f, 1000.0f, 1000.0f };
    float revo2_close_hands_left[6]     = { 1000.0f, 763.0f, 1000.0f, 1000.0f, 1000.0f, 1000.0f };
    float revo2_close_hands_right[6]    = { 1000.0f, 763.0f, 1000.0f, 1000.0f, 1000.0f, 1000.0f };

    float revo2_open_hands_left_normalize[6]      = { 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f };
    float revo2_open_hands_right_normalize[6]     = { 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f };
    float revo2_grip_hands_left_normalize[6]      = { 0.0f };
    float revo2_grip_hands_right_normalize[6]     = { 0.0f };
    float revo2_close_fingers_left_normalize[6]   = { 1.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f };
    float revo2_close_fingers_right_normalize[6]  = { 1.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f };
    float revo2_close_hands_left_normalize[6]     = { 0.0f, 0.237f, 0.0f, 0.0f, 0.0f, 0.0f };
    float revo2_close_hands_right_normalize[6]    = { 0.0f, 0.237f, 0.0f, 0.0f, 0.0f, 0.0f };

    float wuji_open_hands_left[20]     = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 
                                           0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
    float wuji_open_hands_right[20]    = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 
                                           0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
    float wuji_grip_hands_left[20]     = { 0.0f };
    float wuji_grip_hands_right[20]    = { 0.0f };
    float wuji_close_fingers_left[20]  = { 0.0000f, 0.0000f, 0.0000f, 0.0000f, 1.6406f, -0.1745f, 1.6232f, 1.6232f, 1.6406f, 0.0000f, 
                                           1.6232f, 1.6232f, 1.6406f, 0.0000f, 1.6232f, 1.6232f, 1.6404f, 0.0873f, 1.6232f, 1.6232f };
    float wuji_close_fingers_right[20] = { 0.0000f, 0.0000f, 0.0000f, 0.0000f, 1.6406f, 0.1745f, 1.6232f, 1.6232f, 1.6406f, 0.0000f, 
                                           1.6232f, 1.6232f, 1.6406f, 0.0000f, 1.6232f, 1.6232f, 1.6404f, -0.0873f, 1.6232f, 1.6232f };
    float wuji_close_hands_left[20]    = { 0.9599, -0.1745, 0.9599, 1.3963, 1.6406, -0.1745, 1.6232, 1.6232, 1.6406, 0.0000, 
                                           1.6232, 1.6232, 1.6406, 0.0000, 1.6232, 1.6232, 1.6404, 0.0873, 1.6232, 1.6232 };
    float wuji_close_hands_right[20]   = { 0.9599, -0.1745, 0.9599, 1.3963, 1.6406, 0.1745, 1.6232, 1.6232, 1.6406, 0.0000, 
                                           1.6232, 1.6232, 1.6406, 0.0000, 1.6232, 1.6232, 1.6404, -0.0873, 1.6232, 1.6232 };

    float wuji_open_hands_left_normalize[20]     = { 1.0000f, 0.84375f, 0.7686f, 0.7686f, 0.8319f, 0.5000f, 0.7686f, 0.7686f, 0.8319f, 0.5000f, 
                                                     0.7686f, 0.7686f, 0.8319f, 0.5000f, 0.7686f, 0.7686f, 0.8319f, 0.5000f, 0.7686f, 0.7686f };
    float wuji_open_hands_right_normalize[20]    = { 1.0000f, 0.84375f, 0.7686f, 0.7686f, 0.8319f, 0.5000f, 0.7686f, 0.7686f, 0.8319f, 0.5000f, 
                                                     0.7686f, 0.7686f, 0.8319f, 0.5000f, 0.7686f, 0.7686f, 0.8319f, 0.5000f, 0.7686f, 0.7686f };
    float wuji_grip_hands_left_normalize[20]     = { 0.0f };
    float wuji_grip_hands_right_normalize[20]    = { 0.0f };
    float wuji_close_fingers_left_normalize[20]  = { 1.0000f, 0.84375f, 0.7686f, 0.7686f, 0.0000f, 0.6786f, 0.0000f, 0.0000f, 0.0000f, 0.5000f,
                                                     0.0000f, 0.0000f, 0.0000f, 0.5000f, 0.0000f, 0.0000f, 0.0000f, 0.4107f, 0.0000f, 0.0000f };
    float wuji_close_fingers_right_normalize[20] = { 1.0000f, 0.84375f, 0.7686f, 0.7686f, 0.0000f, 0.4107f, 0.0000f, 0.0000f, 0.0000f, 0.5000f, 
                                                     0.0000f, 0.0000f, 0.0000f, 0.5000f, 0.0000f, 0.0000f, 0.0000f, 0.6786f, 0.0000f, 0.0000f };
    float wuji_close_hands_left_normalize[20]    = { 0.4211f, 1.0000f, 0.3140f, 0.1074f, 0.0000f, 0.6786f, 0.0000f, 0.0000f, 0.0000f, 0.5000f, 
                                                     0.0000f, 0.0000f, 0.0000f, 0.5000f, 0.0000f, 0.0000f, 0.0000f, 0.4107f, 0.0000f, 0.0000f };
    float wuji_close_hands_right_normalize[20]   = { 0.4211f, 1.0000f, 0.3140f, 0.1074f, 0.0000f, 0.4107f, 0.0000f, 0.0000f, 0.0000f, 0.5000f, 
                                                     0.0000f, 0.0000f, 0.0000f, 0.5000f, 0.0000f, 0.0000f, 0.0000f, 0.6786f, 0.0000f, 0.0000f };

    float inspire_open_hands_left[6]     = { 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f };
    float inspire_open_hands_right[6]    = { 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f };
    float inspire_grip_hands_left[6]     = { 0.0f };
    float inspire_grip_hands_right[6]    = { 0.0f };
    float inspire_close_fingers_left[6]  = { 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f };
    float inspire_close_fingers_right[6] = { 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f };
    float inspire_close_hands_left[6]    = { 0.0f, 0.0f, 0.0f, 0.0f, 0.2f, 1.0f };
    float inspire_close_hands_right[6]   = { 0.0f, 0.0f, 0.0f, 0.0f, 0.2f, 1.0f };

    float inspire_open_hands_left_normalize[6]     = { 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f };
    float inspire_open_hands_right_normalize[6]    = { 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f };
    float inspire_grip_hands_left_normalize[6]     = { 0.0f };
    float inspire_grip_hands_right_normalize[6]    = { 0.0f };
    float inspire_close_fingers_left_normalize[6]  = { 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f };
    float inspire_close_fingers_right_normalize[6] = { 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f };
    float inspire_close_hands_left_normalize[6]    = { 0.0f, 0.0f, 0.0f, 0.0f, 0.2f, 1.0f };
    float inspire_close_hands_right_normalize[6]   = { 0.0f, 0.0f, 0.0f, 0.0f, 0.2f, 1.0f };
};