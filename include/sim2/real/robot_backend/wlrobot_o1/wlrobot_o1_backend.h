#pragma once
#include "utility/data_buffer.h"
#include "utility/real/wlrobot_tools.h"
#include "sim2/real/robot_backend/robot_backend_registry.h"

class WlrobotO1Backend : public BaseRobotBackend {
public:
    WlrobotO1Backend(std::shared_ptr<const BaseRobotConfig> cfg,
                     const std::string& net_interface,
                     const std::string& hands_type);
    void initChannel() override;
    void shutdownMotionService();
    void initRobotIO();
    void initHgChannels();
    void initHgLowstateChannels() override;
    void initWujiHands();
    void LowStateHgHandler(const void *message);

    void sendCmd(LowCmd_& cmd);
    void sendHandCmd(const CustomTypes::RobotBackendHands& hands) override;
    void sendAction(const CustomTypes::RobotBackendAction& action) override;
    
    // for simulate robot
    void initSimulateChannel() override;
    void LowCmdHgHandler(const void *message);
    void publishLowstate(const CustomTypes::RobotBackendRawState& lowstate) override;
    
    // hands related
    void initHandsChannel() override;
    void initHandStateChannels();
    void leftHandStateHandler(const void *message);
    void rightHandStateHandler(const void *message);
    void getAllHandLimits(const float*& min_left, const float*& max_left, const float*& min_right, const float*& max_right) const override;
    
private:
    uint8_t mode_machine_;
    Mode mode_pr_;
    LowCmd_ low_cmd_;
    LowState_ low_state_;
    std::unique_ptr<ChannelPublisher<LowCmd_>> lowcmd_publisher_;               // publisher
    std::unique_ptr<ChannelSubscriber<LowState_>> lowstate_subscriber_;         // subscriber
    
    // hands related
    HandCmd_ leftHand_cmd_;
    HandState_ leftHand_state_;
    std::unique_ptr<ChannelPublisher<HandCmd_>> leftHandcmd_publisher_;             // publisher
    std::unique_ptr<ChannelSubscriber<HandState_>> leftHandstate_subscriber_;         // subscriber
    
    HandCmd_ rightHand_cmd_;
    HandState_ rightHand_state_;
    std::unique_ptr<ChannelPublisher<HandCmd_>> rightHandcmd_publisher_;              // publisher
    std::unique_ptr<ChannelSubscriber<HandState_>> rightHandstate_subscriber_;          // subscriber

    // for simulate robot
    std::unique_ptr<ChannelSubscriber<LowCmd_>> lowcmd_subscriber_;             
    std::unique_ptr<ChannelPublisher<LowState_>> lowstate_publisher_;    

private:
    static constexpr float maxLimits_left[20]  = { 1.6837f,  0.9271f,  1.6719f,  1.6404f,  1.6104f,  0.3889f,  1.6747f,  1.6344f,  1.625f,   0.3959f,
                                                   1.6789f,  1.6558f,  1.6212f,  0.43f,    1.6631f,  1.6689f,  1.6145f,  0.4298f,  1.6195f, 1.6611f};
    static constexpr float minLimits_left[20]  = {-0.0268f, -0.2206f, -0.5629f, -0.5698f, -0.2826f, -0.3889f, -0.5388f, -0.5944f, -0.2772f, -0.3959f, 
                                                  -0.5444f, -0.5853f, -0.2824f, -0.3394f, -0.5431f, -0.5464f, -0.2847f, -0.36f, -0.5968f, -0.5766f};
                                                  
    static constexpr float maxLimits_right[20] = {-0.0868f, -0.1793f, -0.591f,  -0.5825f, -0.2857f, -0.4456f, -0.5624f, -0.5495f, -0.2875f, -0.4957f, 
                                                  -0.6078f, -0.56f,   -0.2711f, -0.4504f, -0.5712f, -0.5635f, -0.2629f, -0.4003f, -0.5434f, -0.5824f};
    static constexpr float minLimits_right[20] = { 1.6925f,  0.9796f,  1.6443f,  1.6382f,  1.619f,   0.3808f,  1.6535f,  1.6941f,  1.6192f,  0.3381f, 
                                                   1.6325f,  1.6871f,  1.6366f,  0.355f,   1.6425f,  1.6703f,  1.644f,   0.3713f,  1.6713f,  1.664f};
};

static bool registered_o1_backend = [](){
    RobotBackendRegistry::instance().registerBackend(
        "wlrobot_o1",
        [](auto cfg, auto net, auto hands){
            return std::make_unique<WlrobotO1Backend>(cfg, net, hands);
        }
    );
    return true;
}();
