#include <chrono>
#include <thread>
#include "utility/tools.h"
#include "utility/cxxopts.hpp"
#include "config/BaseRobotConfig.h"
#include "tasks/utils/mocap/MocapUEHeadGimbalData.h"
#include "custom/robot/channel/channel_publisher.hpp"
namespace custom = alan::robot::channel;

std::shared_ptr<BaseRobotConfig> cfg = nullptr;


int main(int argc, char** argv) {
    cxxopts::Options options("publisher_GimbalControl", "publish gimbal cmd");
    tools::addCommonRobotOptions(options);
    options.add_options("program")
      ("topic", "dds topic : ue or web", cxxopts::value<std::string>()->default_value("ue"));
    
    auto result = options.parse(argc, argv);
    if(tools::handleCommonCliFlow(result, options)) return 0;
    if (!result.count("config")) {
        FRC_INFO("[Main] \n" << options.help());
        return 0;
    }
    std::string config_name = result["config"].as<std::string>();
    std::string topic       = result["topic"].as<std::string>();
    
    cfg = tools::loadConfig(config_name);

    custom::ChannelFactory::Instance()->Init(cfg->domain_id);
    custom::ChannelPublisher<MocapUEHeadGimbalData_MocapUEHeadGimbalMsg> pub(cfg->getHeadGimbalConfig(cfg->head_gimbal_type).head_gimbal_cmd_topic, &MocapUEHeadGimbalData_MocapUEHeadGimbalMsg_desc);
    pub.InitChannel();

    // construct msg
    MocapUEHeadGimbalData_MocapUEHeadGimbalMsg msg = {0};
    msg.op_value[0] = 400;
    msg.op_value[1] = 1120;
    msg.op_value[2] = 2000;

    FRC_INFO("[Main] Starting...");
    int64_t frame = 0;
    while (true)
    {   
        if(frame % 100 == 0) FRC_INFO("[Main] Sending " << topic << " head gimbal cmd frame " << frame);
        pub.Write(msg);
        frame++;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    
    return 0;
}
