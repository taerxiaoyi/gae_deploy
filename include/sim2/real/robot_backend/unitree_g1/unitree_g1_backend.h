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
    void initHands();
    void initDex3Hands();
    void initSpireHands();
    void LowStateHgHandler(const void *message);

    void sendCmd(LowCmd_& cmd);
    void sendHandCmd(const CustomTypes::RobotBackendHands& hands) override;
    void sendDex3HandCmd(const CustomTypes::RobotBackendHands& hands);
    void sendInspireHandCmd(const CustomTypes::RobotBackendHands& hands);
    void sendAction(const CustomTypes::RobotBackendAction& action) override;
    
    // for simulate robot
    void initSimulateChannel() override;
    void LowCmdHgHandler(const void *message);
    void publishLowstate(const CustomTypes::RobotBackendRawState& lowstate) override;

    // hands related
    void initHandsChannel() override;
    void initHandStateChannels();
    void initDex3HandStateChannels();
    void initInspireHandStateChannels();
    void leftHandStateHandler(const void *message);
    void rightHandStateHandler(const void *message);
    void inspireHandStateHandler(const void *message);
    void getAllHandLimits(const float*& min_left, const float*& max_left, const float*& min_right, const float*& max_right) const override;
    void stopHandsMotors() override;
    
private:
    uint8_t mode_machine_;
    Mode mode_pr_;
    LowCmd_ low_cmd_;
    LowState_ low_state_;
    std::unique_ptr<ChannelPublisher<LowCmd_>> lowcmd_publisher_;               // publisher
    std::unique_ptr<ChannelSubscriber<LowState_>> lowstate_subscriber_;        // subscriber
    std::shared_ptr<unitree::robot::b2::MotionSwitcherClient> msc_;            // shut down motion related service
    
    // dex3 hands related
    HandCmd_ leftHand_cmd_;
    HandState_ leftHand_state_;
    std::unique_ptr<ChannelPublisher<HandCmd_>> leftHandcmd_publisher_;             // publisher
    std::unique_ptr<ChannelSubscriber<HandState_>> leftHandstate_subscriber_;       // subscriber
    
    HandCmd_ rightHand_cmd_;
    HandState_ rightHand_state_;
    std::unique_ptr<ChannelPublisher<HandCmd_>> rightHandcmd_publisher_;              // publisher
    std::unique_ptr<ChannelSubscriber<HandState_>> rightHandstate_subscriber_;        // subscriber

    // inspire hands related
    MotorCmds_ inspireHand_cmd_;
    MotorStates_ inspireHand_state_;

    std::unique_ptr<ChannelPublisher<MotorCmds_>> inspireHandcmd_publisher_;             // publisher
    std::unique_ptr<ChannelSubscriber<MotorStates_>> inspireHandstate_subscriber_;       // subscriber

    // for simulate robot
    std::unique_ptr<ChannelSubscriber<LowCmd_>> lowcmd_subscriber_;             
    std::unique_ptr<ChannelPublisher<LowState_>> lowstate_publisher_;    

private:
    static constexpr float maxLimits_left[7]  = { 1.05f, 1.05f, 1.75f, 0.f, 0.f, 0.f, 0.f };
    static constexpr float minLimits_left[7]  = {-1.05f, -0.724f, 0.f, -1.57f, -1.75f, -1.57f, -1.75f};
    static constexpr float maxLimits_right[7] = { 1.05f, 0.742f, 0.f, 1.57f, 1.75f, 1.57f, 1.75f };
    static constexpr float minLimits_right[7] = {-1.05f, -1.05f, -1.75f, 0.f, 0.f, 0.f, 0.f };

    static constexpr float inspire_maxLimits_left[6]  = { 1.0f, 1.0f, 1.0f, 1.0f, 10.f, 1.0f };
    static constexpr float inspire_minLimits_left[6]  = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    static constexpr float inspire_maxLimits_right[6] = { 1.0f, 1.0f, 1.0f, 1.0f, 10.f, 1.0f };
    static constexpr float inspire_minLimits_right[6] = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
};

static bool registered_g1_backend = [](){
    RobotBackendRegistry::instance().registerBackend(
        "unitree_g1",
        [](auto cfg, auto net, auto hands){
            return std::make_unique<UnitreeG1Backend>(cfg, net, hands);
        }
    );
    return true;
}();



