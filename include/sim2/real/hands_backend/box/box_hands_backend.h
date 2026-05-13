#pragma once

#include "sim2/real/hands_backend/hands_backend_registry.h"

class BoxHandsBackend : public BaseHandsBackend {
public:
    BoxHandsBackend(std::shared_ptr<const BaseRobotConfig> cfg); 
    void initHandsCMDChannel() override;
    void sendHandCmd(const CustomTypes::RobotBackendHands& hands) override;
    void initHandsChannel() override;
    void initHandStateChannel() override;
};

static bool registered_box_hands_backend = [](){
    HandsBackendRegistry::instance().registerHandsBackend(
        "box",
        [](auto cfg){
            return std::make_unique<BoxHandsBackend>(cfg);
        }
    );
    return true;
}();



