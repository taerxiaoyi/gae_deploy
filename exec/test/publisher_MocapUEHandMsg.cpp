#include <chrono>
#include <thread>
#include "utility/cli.h"
#include "utility/tools.h"
#include "utility/logger.h"
#include "utility/cxxopts.hpp"
#include "config/BaseRobotConfig.h"
#include "tasks/utils/mocap/MocapUEHandData.h"
#include "custom/robot/channel/channel_publisher.hpp"
#include "sim2/real/hands_backend/hands_backend_registry.h"
namespace custom = alan::robot::channel;

std::shared_ptr<BaseRobotConfig> config = nullptr;

int main(int argc, char** argv)
{
    ProgramOptions opts;
    std::string exec_name = tools::getExecFileName(argv);

    cxxopts::Options options(exec_name, "publish simulated UE hand pose");
    tools::addCommonRobotOptions(options);
    options.add_options("program")
        ("hand_selection", "Select which hands to control", cxxopts::value<std::string>()->default_value("both"));

    auto result = options.parse(argc, argv);
    if(tools::handleCommonCliFlow(result, options)) return 0;
    if(!tools::getCommonOpts(opts, result)) return -1;
    auto hand_selection = result["hand_selection"].as<std::string>();
    if(!cli::validate_option("hand_selection",hand_selection, {"both", "left", "right"})) return -1;

    config = tools::loadConfig(opts.config_name);
    tools::adjustConfigByOpts(config, opts);

    FRC_HIGHLIGHT("[Main] Use " << config->hands_type);
    // DDS Init
    custom::ChannelFactory::Instance()->Init(config->mocap_domain_id);
    custom::ChannelPublisher<MocapUEHandData_Msg> pub(config->mocap_ue5_hands_topic, &MocapUEHandData_Msg_desc);
    pub.InitChannel();

    auto hand_cfg = config->getHandsConfig(config->hands_type);
    if(hand_cfg.hands_num <= 0) {
        FRC_ERROR("[Main] num of hands must larger than 0");
        std::exit(0);
    }

    std::unique_ptr<BaseHandsBackend> hands_backend = HandsBackendRegistry::instance().create(config);
    CustomTypes::RobotBackendHands robot_backend_hands {hand_cfg.hands_num};
    hands_backend->setHandSelection(hand_selection);
    
    MocapUEHandData_Msg msg = {0};
    msg.handid = hand_cfg.hand_id;
    msg.enable = true;
    msg.dof    = hand_cfg.hands_num;
    
    FRC_INFO("[Main] Starting...");
    int64_t frame = 0;
    std::string action_type = "";
    while (true)
    {
        msg.timestamp = frame;

        if(frame % 900 < 300 ) {
            hands_backend->getMocapOpenHandsAction(robot_backend_hands);
            action_type = "open";
        } else if (frame % 900 < 600) {
            hands_backend->getMocapCloseFingersAction(robot_backend_hands);
            action_type = "close fingers";
        } else {
            hands_backend->getMocapCloseHandsAction(robot_backend_hands);
            action_type = "close hands";
        }
        for (int i = 0; i < hand_cfg.hands_num; ++i) msg.joints[i] = robot_backend_hands.joint_pos[i];
        pub.Write(msg);
        if(frame % 100 == 0) FRC_INFO("[Main] Sending " << config->mocap_ue5_hands_topic << " Mocap hands "<< action_type << " frame " << frame);
        
        frame++;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    return 0;
}