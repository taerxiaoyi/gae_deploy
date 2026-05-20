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
    cxxopts::Options options("publisher_MocapUEHeadGimbalMsg", "publish simulated UE head gimbal cmd");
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
    std::string dds_topic;
    if (topic == "ue") dds_topic = cfg->mocap_ue5_head_gimbal_topic;
#ifdef USE_WEBCTRL
    else if (topic == "web") dds_topic = cfg->mocap_ue5_web_topic;
#endif
    else {
        FRC_ERROR("[Main] Invalid topic type: " << topic << "\n");
        return -1;
    }

    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id);
    custom::ChannelPublisher<MocapUEHeadGimbalData_MocapUEHeadGimbalMsg> pub(dds_topic, &MocapUEHeadGimbalData_MocapUEHeadGimbalMsg_desc);
    pub.InitChannel();

    // construct msg
    MocapUEHeadGimbalData_MocapUEHeadGimbalMsg msg = {0};
    msg.op_value[0] = -5400.0f;
    msg.op_value[1] = 19000.0f;
    msg.op_value[2] = 3000.0f;

    FRC_INFO("[Main] Starting...");
    int64_t frame = 0;
    while (true)
    {   
        if(frame % 100 == 0) FRC_INFO("[Main] Sending " << topic << " Mocap UE head gimbal cmd frame " << frame);
        pub.Write(msg);
        frame++;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    
    return 0;
}
