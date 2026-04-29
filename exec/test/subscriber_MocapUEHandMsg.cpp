#include <chrono>
#include <thread>
#include <iomanip>
#include "tasks/utils/mocap/MocapMsgSubscriber.h"
#include "config/BaseRobotConfig.h"
#include "utility/cxxopts.hpp"
#include "utility/tools.h"
#include "utility/logger.h"

std::shared_ptr<BaseRobotConfig> cfg = nullptr;

int main(int argc, char** argv) {
    cxxopts::Options options("subscriber_hand_class", "Subscribe Mocap Hands Data");
    tools::addCommonRobotOptions(options);

    auto result = options.parse(argc, argv);
    if(tools::handleCommonCliFlow(result, options)) return 0;
    if (!result.count("config")) {
        FRC_INFO("[Main] \n" << options.help());
        return 0;
    }
    GlobalSettings::setLanguage(GlobalSettings::parseLanguage(result["lang"].as<std::string>()));
    
    std::string config_name = result["config"].as<std::string>();
    cfg = tools::loadConfig(config_name);
    cfg->hands_type = result["hands_type"].as<std::string>();

    MocapMsgSubscriber subscriber(cfg, false, true, false);
    const auto& hand_cfg = cfg->getHandsConfig(cfg->hands_type);
    while (true) {
        MocapUEHandData_Msg msg = subscriber.subscribeHand();

        std::cout << "======= Mocap Hand Received =======" << std::endl;
        std::cout << "enable: ";
        std::cout << msg.enable << std::endl;
        std::cout << "handid: ";
        std::cout << msg.handid << std::endl;
        std::cout << "Mocap Hand: [";
        for (int i = 0; i < hand_cfg.hands_num; ++i) std::cout << msg.joints[i] << (i < hand_cfg.hands_num - 1 ? ", " : "]\n");

        dds_sleepfor(DDS_MSECS(20)); 
    }
}

