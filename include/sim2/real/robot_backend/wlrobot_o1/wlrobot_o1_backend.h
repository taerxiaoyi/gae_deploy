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
    void shutdownMotionService() override;
    void initHgChannels() override;
    void initHgLowstateChannels() override;
    void initWujiHandsCMDChannel() override;
    void initRevo2HandsCMDChannel() override;
    void LowStateHgHandler(const void *message);

    void sendCmd(LowCmd_& cmd);
    void sendHandCmd(const CustomTypes::RobotBackendHands& hands) override;
    void sendWujiHandCmd(const CustomTypes::RobotBackendHands& hands);
    void sendBrainCoHandCmd(const CustomTypes::RobotBackendHands& hands);
    void sendAction(const CustomTypes::RobotBackendAction& action) override;
    
    // for simulate robot
    void initSimulateChannel() override;
    void LowCmdHgHandler(const void *message);
    void publishLowstate(const CustomTypes::RobotBackendRawState& lowstate) override;
    
    // hands related
    void initHandsChannel() override;
    void initWujiStateChannel() override;
    void wujiLeftHandStateHandler(const void *message);
    void wujiRightHandStateHandler(const void *message);
    void initRevo2StateChannel() override;
    void revo2LeftHandStateHandler(const void *message);
    void revo2RightHandStateHandler(const void *message);
    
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

    // brainco hands related
    BrainCoHandCmd_ brainCoLeftHand_cmd_;
    BrainCoHandState_ brainCoLeftHand_state_;
    std::unique_ptr<ChannelPublisher<BrainCoHandCmd_>> brainCoLeftHandcmd_publisher_;             // publisher
    std::unique_ptr<ChannelSubscriber<BrainCoHandState_>> brainCoLeftHandstate_subscriber_;         // subscriber

    BrainCoHandCmd_ brainCoRightHand_cmd_;
    BrainCoHandState_ brainCoRightHand_state_;
    std::unique_ptr<ChannelPublisher<BrainCoHandCmd_>> brainCoRightHandcmd_publisher_;             // publisher
    std::unique_ptr<ChannelSubscriber<BrainCoHandState_>> brainCoRightHandstate_subscriber_;         // subscriber

    // for simulate robot
    std::unique_ptr<ChannelSubscriber<LowCmd_>> lowcmd_subscriber_;             
    std::unique_ptr<ChannelPublisher<LowState_>> lowstate_publisher_;    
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
