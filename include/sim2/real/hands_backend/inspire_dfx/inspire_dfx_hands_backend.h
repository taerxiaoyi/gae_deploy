#pragma once

#include "utility/real/unitree_tools.h"
#include "sim2/real/hands_backend/hands_backend_registry.h"

class InspireDfxHandsBackend : public BaseHandsBackend {
public:
    InspireDfxHandsBackend(std::shared_ptr<const BaseRobotConfig> cfg);
    void initHandsCMDChannel() override;
    void HandStateHandler(const void *message);
    void sendHandCmd(const CustomTypes::RobotBackendHands& hands) override;
    void initHandsChannel() override;
    void initHandStateChannel() override;
    void stopHandsMotors() override;
    
private:
    // inspire hands related
    MotorCmds_ hands_cmd_;
    std::unique_ptr<ChannelPublisher<MotorCmds_>> handscmd_publisher_;             // publisher
    std::unique_ptr<ChannelSubscriber<MotorStates_>> handstate_subscriber_;       // subscriber
};

static bool registered_inspire_dfx_hands_backend = [](){
    HandsBackendRegistry::instance().registerHandsBackend(
        "inspire_dfx",
        [](auto cfg){
            return std::make_unique<InspireDfxHandsBackend>(cfg);
        }
    );
    return true;
}();



