#include <iostream>
#include <chrono>
#include <thread>
#include "config/BaseRobotConfig.h"
#include "utility/cxxopts.hpp"
#include "utility/tools.h"
#include "tasks/utils/mocap/InfInfoMsg.h"

#include "custom/robot/channel/channel_subscriber.hpp"
namespace custom = alan::robot::channel;

std::shared_ptr<BaseRobotConfig> cfg = nullptr;

// =============== 回调函数 ===============
void PrintMsg(const WR_GAE_InfInfo_Msg& msg) {
    std::cout << "============== [Subscriber] Got ==============\n";

    std::cout << "inference_latency: " << msg.latency << std::endl;
    std::cout << "stddev: " << msg.stddev << std::endl;
    std::cout << "timestamp: " << msg.timestamp << std::endl;

    std::cout << "===============================================\n";
}

int main(int argc, char** argv) {
    cxxopts::Options options("subscriber", "Subscribed info.");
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

    std::unique_ptr<custom::ChannelSubscriber<WR_GAE_InfInfo_Msg>> infInfo_subscriber_;
    
    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id);
    FRC_INFO("Subscriber starting ...");
    infInfo_subscriber_ = std::make_unique<custom::ChannelSubscriber<WR_GAE_InfInfo_Msg>>(
        "WR/InfInfo", 
        &WR_GAE_InfInfo_Msg_desc,
        PrintMsg
    );
    infInfo_subscriber_->InitChannel(); 

    // 主循环只需防止进程退出
    while (true) {
        std::this_thread::sleep_for(std::chrono::seconds(1));
    }

    return 0;
}

