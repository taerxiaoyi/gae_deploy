#pragma once

#include "utility/real/wlrobot_tools.h"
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
    
private:
    // left hand
    BrainCoHandCmd_ leftHand_cmd_;
    std::unique_ptr<ChannelPublisher<BrainCoHandCmd_>> leftHandcmd_publisher_;             // publisher
    std::unique_ptr<ChannelSubscriber<BrainCoHandState_>> leftHandstate_subscriber_;       // subscriber
    
    // right hand
    BrainCoHandCmd_ rightHand_cmd_;
    std::unique_ptr<ChannelPublisher<BrainCoHandCmd_>> rightHandcmd_publisher_;              // publisher
    std::unique_ptr<ChannelSubscriber<BrainCoHandState_>> rightHandstate_subscriber_;        // subscriber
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



