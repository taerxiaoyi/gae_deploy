#include <chrono>
#include <thread>
#include <iomanip>
#include "utility/tools.h"
#include "utility/logger.h"
#include "utility/cxxopts.hpp"
#include "config/BaseRobotConfig.h"
#include "tasks/utils/mocap/MocapMsgSubscriber.h"

std::shared_ptr<BaseRobotConfig> cfg = nullptr;

int main(int argc, char** argv) {
    cxxopts::Options options("subscriber_MocapUEHeadGimbalMsg", "Subscribe MocapUEHeadGimbal Data");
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

    MocapMsgSubscriber subscriber(cfg, false, false, false, true);

    while (true) {
        MocapUEHeadGimbalData_Msg msg = subscriber.subscribeHeadGimbal();

        std::cout << "======= Mocap Head Gimbal Received =======" << std::endl;
        std::cout << "Mocap Head Gimbal Value: [";
        for (int i = 0; i < 3; ++i) std::cout << msg.op_value[i] << (i < 2 ? ", " : "]\n");

        dds_sleepfor(DDS_MSECS(20)); 
    }
}

