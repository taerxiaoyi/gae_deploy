#include <iostream>
#include <chrono>
#include <thread>
#include "config/BaseRobotConfig.h"
#include "utility/cxxopts.hpp"
#include "wlrobot/robot/channel/channel_publisher.hpp"
#include "tasks/utils/mocap/MocapUEG1Msg.h"
#include "utility/tools.h"

#define LOG_USE_COLOR 1
#define LOG_USE_PREFIX 1
#include "utility/logger.h"

namespace custom = wlrobot::robot::channel;

std::shared_ptr<BaseRobotConfig> cfg = nullptr;

int main(int argc, char** argv) {
    cxxopts::Options options("check_G1Robot_input", "Check G1 robot input and visualize using Mujoco viewer");
    options.add_options()
        ("c,config", "Config name (e.g., g1_eman)", cxxopts::value<std::string>())
        ("h,help", "Print usage");

    auto result = options.parse(argc, argv);
    if (result.count("help") || !result.count("config")) {
        std::cout << options.help() << std::endl;
        return 0;
    }
    std::string config_name = result["config"].as<std::string>();
    cfg = tools::loadConfig(config_name);

    FRC_INFO("[Publisher] Starting...\n");
    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id);
    custom::ChannelPublisher<MocapUEG1Data_MocapUEG1Msg> pub(cfg->mocap_ue5_topic, &MocapUEG1Data_MocapUEG1Msg_desc);
    pub.InitChannel();

    // 构造消息
    MocapUEG1Data_MocapUEG1Msg msg = {0};

    for (int i = 0; i < 45; ++i) {
        msg.xyz[i] = 0.1f * i;
    }

    for (int i = 0; i < 60; ++i) {
        msg.wxyz[i] = 0.1f * i;
    }

    for (int i = 0; i < 15; ++i) {
        msg.fingers[i] = 0.1f * i;
    }

    int j = 0;
    while (true)
    {   
        j++;
        FRC_INFO("[Publisher] Sending MocapUEG1Msg frame " << j << "\n");
        pub.Write(msg);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    
    FRC_INFO("[Publisher] Done");
    return 0;
}
