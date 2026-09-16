#pragma once

#include "utility/real/unitree_tools.h"
#include "utility/real/hands/unitree_dex3_tools.h"
#include "sim2/real/hands_backend/hands_backend_registry.h"

class Dex3HandsBackend : public BaseHandsBackend {
public:
    Dex3HandsBackend(std::shared_ptr<const BaseRobotConfig> cfg);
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

static bool registered_dex3_hands_backend = [](){
    HandsBackendRegistry::instance().registerHandsBackend(
        "dex3",
        [](auto cfg){
            return std::make_unique<Dex3HandsBackend>(cfg);
        }
    );
    return true;
}();



