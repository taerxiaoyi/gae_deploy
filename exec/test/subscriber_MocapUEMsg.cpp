#include <chrono>
#include <thread>
#include <iomanip>
#include "utility/tools.h"
#include "utility/logger.h"
#include "utility/cxxopts.hpp"
#include "config/BaseRobotConfig.h"
#include "tasks/utils/mocap/MocapMsgSubscriber.h"

std::shared_ptr<BaseRobotConfig> config = nullptr;

int main(int argc, char** argv) {
    ProgramOptions opts;
    std::string exec_name = tools::getExecFileName(argv);
    cxxopts::Options options(exec_name, "Subscribe Mocap Data");
    tools::addCommonRobotOptions(options);

    auto result = options.parse(argc, argv);
    if(tools::handleCommonCliFlow(result, options)) return 0;
    if(!tools::getCommonOpts(opts, result)) return -1;

    config = tools::loadConfig(opts.config_name);
    tools::adjustConfigByOpts(config, opts);

    MocapMsgSubscriber subscriber(config, true, false, false);

    while (true) {
        MocapUE_Msg msg = subscriber.subscribeMsg();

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

