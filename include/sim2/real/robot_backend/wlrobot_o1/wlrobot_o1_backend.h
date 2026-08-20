#pragma once

#include "utility/real/wlrobot_tools.h"
#include "sim2/real/robot_backend/robot_backend_registry.h"

class WlrobotO1Backend : public BaseRobotBackend {
public:
    WlrobotO1Backend(std::shared_ptr<const BaseRobotConfig> cfg,
                     const std::string& net_interface,
                     const std::string& hands_type);
    void initChannel() override;
    void shutdownMotionService() override;
    void initRobotStateChannels();
    void initHgChannels() override;
    void initHgLowstateChannels() override;
    void LowStateHgHandler(const void *message);
    void RobotStateHandler(const void *message);

    void sendCmd(LowCmd_& cmd);
    void sendAction(const CustomTypes::RobotBackendAction& action) override;
    
    // for simulate robot
    void initSimulateChannel() override;
    void LowCmdHgHandler(const void *message);
    void publishLowstate(const CustomTypes::RobotBackendRawState& lowstate) override;
    void publishRobotstate();

    // for gae model switch
    bool isGAEMode() override;
    
private:
    uint8_t mode_machine_;
    Mode mode_pr_;
    LowCmd_ low_cmd_;
    LowState_ low_state_;
    std::unique_ptr<ChannelPublisher<LowCmd_>> lowcmd_publisher_;               // publisher
    std::unique_ptr<ChannelSubscriber<LowState_>> lowstate_subscriber_;         // subscriber
    
    std::unique_ptr<ChannelPublisher<RobotstateSwitch_>> robot_state_switch_publisher_;    // Robot state switch publisher
    std::unique_ptr<ChannelPublisher<Robotstate_>> robot_state_publisher_;               // Robot state subscriber
    std::unique_ptr<ChannelSubscriber<Robotstate_>> robot_state_subscriber_;               // Robot state subscriber
    RobotState target_robot_state_ = RobotState::DEBUG_MODE;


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
