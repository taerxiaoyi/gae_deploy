#include <chrono>
#include <thread>
#include <iomanip>
#include "utility/cli.h"
#include "utility/tools.h"
#include "utility/logger.h"
#include "utility/cxxopts.hpp"
#include "config/BaseRobotConfig.h"
#include "tasks/utils/mocap/MocapUEHandData.h" 
#include "custom/robot/channel/channel_subscriber.hpp"
namespace custom = alan::robot::channel;

std::shared_ptr<BaseRobotConfig> config = nullptr;

void printHandsState(const MocapUEHandData_Msg& msg) {
    FRC_INFO("========== Hand State ==========");
    std::ostringstream oss;
    oss << "Hand State: ";
    for (float v : msg.joints) oss << v << " ";
    FRC_INFO(oss.str());
    FRC_INFO("==================================");
}

int main(int argc, char** argv) {
    ProgramOptions opts;
    std::string exec_name = tools::getExecFileName(argv);
    cxxopts::Options options(exec_name, "Subscribe Hand State");
    tools::addCommonRobotOptions(options);

    auto result = options.parse(argc, argv);
    if(tools::handleCommonCliFlow(result, options)) return 0;
    if(!tools::getCommonOpts(opts, result)) return -1;
    
    config = tools::loadConfig(opts.config_name);
    tools::adjustConfigByOpts(config, opts);

    custom::ChannelFactory::Instance()->Init(config->mocap_domain_id);
    custom::ChannelSubscriber<MocapUEHandData_Msg> sub(
        config->hands_state_topic,
        &MocapUEHandData_Msg_desc,
        printHandsState
    );
    sub.InitChannel();

    while (true) {
        std::this_thread::sleep_for(std::chrono::seconds(1));
    }
}

