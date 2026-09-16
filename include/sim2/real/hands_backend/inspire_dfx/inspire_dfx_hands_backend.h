#pragma once

#include "utility/real/unitree_tools.h"
#include "utility/real/hands/inspire_dfx_tools.h"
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
    
    // for simulate hands
    void initSimulateChannel() override;
    void handsCmdHandler(const void *message);
    void publishHandstate(const CustomTypes::RobotBackendRawHandState& raw_hand_state) override;
    
private:
    // inspire hands related
    HandCmd_ hands_cmd_;
    std::unique_ptr<ChannelPublisher<HandCmd_>> handscmd_publisher_;             // publisher
    std::unique_ptr<ChannelSubscriber<HandState_>> handstate_subscriber_;       // subscriber

    // for simulate hands
    std::unique_ptr<ChannelPublisher<HandState_>> handstate_publisher_;
    std::unique_ptr<ChannelSubscriber<HandCmd_>>  handscmd_subscriber_;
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



