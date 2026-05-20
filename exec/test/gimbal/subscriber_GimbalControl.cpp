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

std::shared_ptr<BaseRobotConfig> cfg = nullptr;

void printHeadGimbalData(const MocapUEHeadGimbalData_MocapUEHeadGimbalMsg& msg) {
    FRC_HIGHLIGHT(msg.op_value[0] << ": " << msg.op_value[1] << ": " << msg.op_value[2]);
}

int main(int argc, char** argv) {
    cxxopts::Options options("subscriber_GimbalControl", "Subscribe GimbalControl Data");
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

    custom::ChannelFactory::Instance()->Init(cfg->domain_id);
    custom::ChannelSubscriber<MocapUEHeadGimbalData_MocapUEHeadGimbalMsg> sub(
        cfg->getHeadGimbalConfig(cfg->head_gimbal_type).head_gimbal_cmd_topic,
        &MocapUEHeadGimbalData_MocapUEHeadGimbalMsg_desc,
        printHeadGimbalData
    );
    sub.InitChannel();

    while (true) {
        std::this_thread::sleep_for(std::chrono::seconds(1));
    }
}

