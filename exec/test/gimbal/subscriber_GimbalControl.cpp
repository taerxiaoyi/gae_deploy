#include <chrono>
#include <thread>
#include <iomanip>
#include "utility/tools.h"
#include "utility/logger.h"
#include "utility/cxxopts.hpp"
#include "config/BaseRobotConfig.h"
#include "tasks/utils/mocap/MocapUEHeadGimbalData.h"
#include "custom/robot/channel/channel_subscriber.hpp"
namespace custom = alan::robot::channel;

std::shared_ptr<BaseRobotConfig> config = nullptr;

void printHeadGimbalData(const MocapUEHeadGimbalData_Msg& msg) {
    FRC_HIGHLIGHT(msg.op_value[0] << ": " << msg.op_value[1] << ": " << msg.op_value[2]);
}

int main(int argc, char** argv) {
    ProgramOptions opts;
    std::string exec_name = tools::getExecFileName(argv);
    cxxopts::Options options(exec_name, "Subscribe GimbalControl Data");
    tools::addCommonRobotOptions(options);

    auto result = options.parse(argc, argv);
    if(tools::handleCommonCliFlow(result, options)) return 0;
    if(!tools::getCommonOpts(opts, result)) return -1;
    
    config = tools::loadConfig(opts.config_name);
    tools::adjustConfigByOpts(config, opts);

    auto head_gimbal_config = config->getHeadGimbalConfig(config->head_gimbal_type);
    
    custom::ChannelFactory::Instance()->Init(config->domain_id);
    custom::ChannelSubscriber<MocapUEHeadGimbalData_Msg> sub(
        head_gimbal_config.head_gimbal_cmd_topic,
        &MocapUEHeadGimbalData_Msg_desc,
        printHeadGimbalData
    );
    sub.InitChannel();

    while (true) {
        std::this_thread::sleep_for(std::chrono::seconds(1));
    }
}

