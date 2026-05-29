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
    cxxopts::Options options(exec_name, "Subscribe MocapUEHeadGimbal Data");
    tools::addCommonRobotOptions(options);

    auto result = options.parse(argc, argv);
    if(tools::handleCommonCliFlow(result, options)) return 0;
    if(!tools::getCommonOpts(opts, result)) return -1;
    
    config = tools::loadConfig(opts.config_name);
    tools::adjustConfigByOpts(config, opts);

    MocapMsgSubscriber subscriber(config, false, false, false, true);

    while (true) {
        MocapUEHeadGimbalData_Msg msg = subscriber.subscribeHeadGimbal();

        std::cout << "======= Mocap Head Gimbal Received =======" << std::endl;
        std::cout << "Mocap Head Gimbal Value: [";
        for (int i = 0; i < 3; ++i) std::cout << msg.op_value[i] << (i < 2 ? ", " : "]\n");

        dds_sleepfor(DDS_MSECS(20)); 
    }
}

