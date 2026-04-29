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
    cxxopts::Options options("subscriber_class", "Subscribe Mocap Data");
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

    MocapMsgSubscriber subscriber(cfg, true, false, false);

    while (true) {
        WR_GAE_MocapUE_Msg msg = subscriber.subscribe();

        std::cout << "======= Mocap Frame Received =======" << std::endl;
        std::cout << "fps: ";
        std::cout << msg.fps << std::endl;

        std::cout << "timestamp: ";
        std::cout << msg.timestamp << std::endl;

        std::cout << "xyz (45): [";
        for (int i = 0; i < 45; ++i) std::cout << msg.xyz[i] << (i < 44 ? ", " : "]\n");

        std::cout << "wxyz (60): [";
        for (int i = 0; i < 60; ++i) std::cout << msg.wxyz[i] << (i < 59 ? ", " : "]\n");

        std::cout << "fingers (15): [";
        for (int i = 0; i < 14; ++i) std::cout << msg.fingers[i] << (i < 13 ? ", " : "]\n");

        dds_sleepfor(DDS_MSECS(20)); 
    }
}

