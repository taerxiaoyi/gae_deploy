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

std::shared_ptr<BaseRobotConfig> cfg = nullptr;

int main(int argc, char** argv)
{
    cxxopts::Options options("publisher_MocapUEHandMsg", "publish simulated UE hand pose");
    tools::addCommonRobotOptions(options);
    options.add_options("program")
      ("topic", "dds topic : ue or web", cxxopts::value<std::string>()->default_value("ue"));

    auto result = options.parse(argc, argv);
    if (tools::handleCommonCliFlow(result, options)) return 0;

    if (!result.count("config")) {
        FRC_INFO("[Main]\n" << options.help());
        return 0;
    }

    std::string config_name = result["config"].as<std::string>();
    std::string hands_type  = result["hands_type"].as<std::string>();
    std::string topic       = result["topic"].as<std::string>();

    cfg = tools::loadConfig(config_name);
    cfg->hands_type = hands_type;
    cfg->checkHandTypeValidity(cfg->hands_type);
    if(!cli::validate_option("hands_type", cfg->hands_type, {"box", "dex3", "wuji", "inspire_dfx", "brainco_revo2"})) return -1;
    FRC_HIGHLIGHT("[Main] Use " << cfg->hands_type);
    
    std::string dds_topic;
    if (topic == "ue") dds_topic = cfg->mocap_ue5_hands_topic;
#ifdef USE_WEBCTRL
    else if (topic == "web") dds_topic = cfg->mocap_ue5_hands_web_topic;
#endif
    else {
        FRC_ERROR("[Main] Invalid topic type: " << topic << "\n");
        return -1;
    }

    // DDS Init
    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id);
    custom::ChannelPublisher<MocapUEHandData_Msg> pub(dds_topic, &MocapUEHandData_Msg_desc);
    pub.InitChannel();

    auto hand_cfg = cfg->getHandsConfig(cfg->hands_type);
    if(hand_cfg.hands_num <= 0) {
        FRC_ERROR("[Main] num of hands must larger than 0");
        std::exit(0);
    }

    std::unique_ptr<BaseHandsBackend> hands_backend = HandsBackendRegistry::instance().create(cfg);
    CustomTypes::RobotBackendHands robot_backend_hands {hand_cfg.hands_num};
    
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
        if(frame % 100 == 0) FRC_INFO("[Main] Sending " << topic << " Mocap hands "<< action_type << " frame " << frame);
        
        frame++;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    return 0;
}