#include <chrono>
#include <thread>
#include <iomanip>
#include "utility/cli.h"
#include "utility/tools.h"
#include "utility/logger.h"
#include "utility/cxxopts.hpp"
#include "config/BaseRobotConfig.h"
#include "tasks/utils/mocap/MocapMsgSubscriber.h"

std::shared_ptr<BaseRobotConfig> config = nullptr;

int main(int argc, char** argv) {
    ProgramOptions opts;
    std::string exec_name = tools::getExecFileName(argv);
    cxxopts::Options options(exec_name, "Subscribe Mocap Hands Data");
    tools::addCommonRobotOptions(options);

    auto result = options.parse(argc, argv);
    if(tools::handleCommonCliFlow(result, options)) return 0;
    if(!tools::getCommonOpts(opts, result)) return -1;
    
    config = tools::loadConfig(opts.config_name);
    tools::adjustConfigByOpts(config, opts);

    FRC_HIGHLIGHT("[Main] Use " << config->hands_type);

    MocapMsgSubscriber subscriber(config, false, true, false);
    const auto& hand_cfg = config->getHandsConfig(config->hands_type);
    if(hand_cfg.hands_num <= 0) {
        FRC_ERROR("[Main] num of hands must larger than 0");
        std::exit(0);
    }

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

