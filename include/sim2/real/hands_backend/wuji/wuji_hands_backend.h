#pragma once

#include "utility/real/wlrobot_tools.h"
#include "sim2/real/hands_backend/hands_backend_registry.h"

class WujiHandsBackend : public BaseHandsBackend {
public:
    WujiHandsBackend(std::shared_ptr<const BaseRobotConfig> cfg);
    void initHandsCMDChannel() override;
    void leftHandStateHandler(const void *message);
    void rightHandStateHandler(const void *message);
    void sendHandCmd(const CustomTypes::RobotBackendHands& hands) override;
    void initHandsChannel() override;
    void initHandStateChannel() override;
    void stopHandsMotors() override;
    
private:
    // left hand
    HandCmd_ leftHand_cmd_;
    std::unique_ptr<ChannelPublisher<HandCmd_>> leftHandcmd_publisher_;             // publisher
    std::unique_ptr<ChannelSubscriber<HandState_>> leftHandstate_subscriber_;       // subscriber
    
    // right hand
    HandCmd_ rightHand_cmd_;
    std::unique_ptr<ChannelPublisher<HandCmd_>> rightHandcmd_publisher_;              // publisher
    std::unique_ptr<ChannelSubscriber<HandState_>> rightHandstate_subscriber_;        // subscriber
};

static bool registered_wuji_hands_backend = [](){
    HandsBackendRegistry::instance().registerHandsBackend(
        "wuji",
        [](auto cfg){
            return std::make_unique<WujiHandsBackend>(cfg);
        }
    );
    return true;
}();



