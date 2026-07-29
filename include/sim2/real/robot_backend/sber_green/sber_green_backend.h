#pragma once

#include "utility/real/unitree_tools.h"
#include "sim2/real/robot_backend/robot_backend_registry.h"

class SberGreenBackend : public BaseRobotBackend {
public:
    SberGreenBackend(std::shared_ptr<const BaseRobotConfig> cfg,
                     const std::string& net_interface,
                     const std::string& hands_type);
    void initChannel() override;
    void shutdownMotionService() override;
    void initHgChannels() override;
    void initHgLowstateChannels() override; // robot sync
    void LowStateHgHandler(const void *message);

    void sendCmd(LowCmd_& cmd);
    void sendAction(const CustomTypes::RobotBackendAction& action) override;
    
    // for simulate robot
    void initSimulateChannel() override;
    void LowCmdHgHandler(const void *message);
    void publishLowstate(const CustomTypes::RobotBackendRawState& lowstate) override;

private:
    uint8_t mode_machine_;
    Mode mode_pr_;
    LowCmd_ low_cmd_;
    LowState_ low_state_;
    std::unique_ptr<ChannelPublisher<LowCmd_>> lowcmd_publisher_;               // publisher
    std::unique_ptr<ChannelSubscriber<LowState_>> lowstate_subscriber_;        // subscriber
    std::shared_ptr<unitree::robot::b2::MotionSwitcherClient> msc_;            // shut down motion related service
    
    // for simulate robot
    std::unique_ptr<ChannelSubscriber<LowCmd_>> lowcmd_subscriber_;             
    std::unique_ptr<ChannelPublisher<LowState_>> lowstate_publisher_;    
};

static bool registered_green_backend = [](){
    RobotBackendRegistry::instance().registerBackend(
        "sber_green",
        [](auto cfg, auto net, auto hands){
            return std::make_unique<SberGreenBackend>(cfg, net, hands);
        }
    );
    return true;
}();



