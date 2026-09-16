#pragma once

#include "utility/real/wlrobot_tools.h"
#include "utility/real/hands/brainco_revo2_tools.h"
#include "sim2/real/hands_backend/hands_backend_registry.h"

class BraincoRevo2HandsBackend : public BaseHandsBackend {
public:
    BraincoRevo2HandsBackend(std::shared_ptr<const BaseRobotConfig> cfg);
    void initHandsCMDChannel() override;
    void leftHandStateHandler(const void *message);
    void rightHandStateHandler(const void *message);
    void sendHandCmd(const CustomTypes::RobotBackendHands& hands) override;
    void initHandsChannel() override;
    void initHandStateChannel() override;
    void stopHandsMotors() override;
    
    // for simulate hands
    void initSimulateChannel() override;
    void leftHandCmdHandler(const void *message);
    void rightHandCmdHandler(const void *message);
    void publishHandstate(const CustomTypes::RobotBackendRawHandState& raw_hand_state) override;
    
private:
    // left hand
    HandCmd_ leftHand_cmd_;
    std::unique_ptr<ChannelPublisher<HandCmd_>> leftHandcmd_publisher_;             // publisher
    std::unique_ptr<ChannelSubscriber<HandState_>> leftHandstate_subscriber_;       // subscriber
    
    // right hand
    HandCmd_ rightHand_cmd_;
    std::unique_ptr<ChannelPublisher<HandCmd_>> rightHandcmd_publisher_;              // publisher
    std::unique_ptr<ChannelSubscriber<HandState_>> rightHandstate_subscriber_;        // subscriber

    // for simulate hands
    std::unique_ptr<ChannelPublisher<HandState_>> leftHandstate_publisher_;
    std::unique_ptr<ChannelSubscriber<HandCmd_>>  leftHandcmd_subscriber_;
    std::unique_ptr<ChannelPublisher<HandState_>> rightHandstate_publisher_;
    std::unique_ptr<ChannelSubscriber<HandCmd_>>  rightHandcmd_subscriber_;
};

static bool registered_brainco_revo2_hands_backend = [](){
    HandsBackendRegistry::instance().registerHandsBackend(
        "brainco_revo2",
        [](auto cfg){
            return std::make_unique<BraincoRevo2HandsBackend>(cfg);
        }
    );
    return true;
}();



