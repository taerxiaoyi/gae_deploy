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
    void shutdownMotionService();
    void initRobotIO();
    void initHgChannels();
    void initHgLowstateChannels() override;
    void initDex3Hands();
    void waitForLowState() override;
    void LowStateHgHandler(const void *message);
    bool isConnected() const override;

    bool getRawState(CustomTypes::RobotBackendRawState& out) override;
    void sendCmd(LowCmd_& cmd);
    void sendAction(const CustomTypes::RobotBackendAction& action) override;
    
private:
    // unitree sdk
    uint8_t mode_machine_;
    Mode mode_pr_;
    LowCmd_ low_cmd_;
    LowState_ low_state_;
    DataBuffer<CustomTypes::RobotBackendRawState> raw_state_buffer_;
    std::unique_ptr<ChannelPublisher<LowCmd_>> lowcmd_publisher_;               // publisher
    std::unique_ptr<ChannelSubscriber<LowState_>> lowstate_subscriber_;        // subscriber

    std::atomic<int64_t> last_msg_time_ns_{0};
};

static bool registered_o1_backend = [](){
    RobotBackendRegistry::instance().registerBackend(
        "o1_eman",
        [](auto cfg, auto net, auto hands){
            return std::make_unique<WlrobotO1Backend>(cfg, net, hands);
        }
    );
    return true;
}();
