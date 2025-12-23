#pragma once
#include "utility/data_buffer.h"
#include "utility/real/unitree_tools.h"
#include "sim2/real/robot_backend/robot_backend_registry.h"

class UnitreeG1Backend : public BaseRobotBackend {
public:
    UnitreeG1Backend(std::shared_ptr<const BaseRobotConfig> cfg,
                     const std::string& net_interface,
                     const std::string& hands_type);
    void initChannel() override;
    void shutdownMotionService();
    void initRobotIO();
    void initHgChannels();
    void initHgLowstateChannels() override; // robot sync
    void initDex3Hands();
    void waitForLowState() override;
    void LowStateHgHandler(const void *message);
    bool isConnected() const override;

    bool getRawState(CustomTypes::RobotBackendRawState& out) override;
    void sendCmd(LowCmd_& cmd);
    void sendHandCmd(HandCmd_& leftHand_cmd_, HandCmd_& rightHand_cmd_);
    void sendAction(const CustomTypes::RobotBackendAction& action) override;
    
    // for simulate robot
    void initSimulateChannel() override;
    void LowCmdHgHandler(const void *message);
    bool getRawAction(CustomTypes::RobotBackendAction& out) override;
    void publishLowstate(const CustomTypes::RobotBackendRawState& lowstate) override;
    
private:
    // unitree sdk
    uint8_t mode_machine_;
    Mode mode_pr_;
    LowCmd_ low_cmd_;
    LowState_ low_state_;
    DataBuffer<CustomTypes::RobotBackendRawState> raw_state_buffer_;
    std::unique_ptr<ChannelPublisher<LowCmd_>> lowcmd_publisher_;               // publisher
    std::unique_ptr<ChannelSubscriber<LowState_>> lowstate_subscriber_;        // subscriber
    std::shared_ptr<unitree::robot::b2::MotionSwitcherClient> msc_;             // shut down motion related service
    
    // hands related
    HandCmd_ leftHand_cmd_;
    HandState_ leftHand_state_;
    std::unique_ptr<ChannelPublisher<HandCmd_>> leftHandcmd_publisher_;             // publisher
    std::unique_ptr<ChannelSubscriber<HandCmd_>> leftHandstate_subscriber_;         // subscriber
    
    HandCmd_ rightHand_cmd_;
    HandState_ rightHand_state_;
    std::unique_ptr<ChannelPublisher<HandCmd_>> rightHandcmd_publisher_;              // publisher
    std::unique_ptr<ChannelSubscriber<HandCmd_>> rightHandstate_subscriber_;         // subscriber

    std::atomic<int64_t> last_msg_time_ns_{0};

    // for simulate robot
    DataBuffer<CustomTypes::RobotBackendAction> raw_action_buffer_;
    std::unique_ptr<ChannelSubscriber<LowCmd_>> lowcmd_subscriber_;             
    std::unique_ptr<ChannelPublisher<LowState_>> lowstate_publisher_;    
};

static bool registered_g1_backend = [](){
    RobotBackendRegistry::instance().registerBackend(
        "g1_eman",
        [](auto cfg, auto net, auto hands){
            return std::make_unique<UnitreeG1Backend>(cfg, net, hands);
        }
    );
    return true;
}();



