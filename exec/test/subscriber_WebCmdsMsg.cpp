#include <iostream>
#include <chrono>
#include <thread>
#include "config/BaseRobotConfig.h"
#include "utility/cxxopts.hpp"
#include "tasks/utils/mocap/WebCmdsMsg.h"
#include "utility/tools.h"

#include "custom/robot/channel/channel_subscriber.hpp"
namespace custom = alan::robot::channel;

std::shared_ptr<BaseRobotConfig> cfg = nullptr;

// =============== 回调函数 ===============
void PrintMsg(const WR_GAE_WebCmds_Msg& msg) {
    std::cout << "====== [Subscriber] Got ======\n";
    std::cout << "cmds: " << msg.cmds << std::endl;
    std::cout << "timestamp: " << msg.timestamp << std::endl;
    std::cout << "===============================================\n";
}

int main(int argc, char** argv) {
    cxxopts::Options options("subscriber", "Subscribed info");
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

    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id);
    FRC_INFO("Subscriber starting ...");

    // ================= 选择 topic =================
    std::cout << "Select topic:\n";
    std::cout << "  0 -> WR/WebCmds\n";
    std::cout << "  1 -> WR/CmdsResponse\n";
    std::cout << "Input (0 or 1): ";

    int choice = -1;
    std::cin >> choice;

    std::string topic_name;
    if (choice == 0) {
        topic_name = "WR/WebCmds";
    } else if (choice == 1) {
        topic_name = "WR/CmdsResponse";
    } else {
        std::cerr << "[ERROR] Invalid input, must be 0 or 1\n";
        return -1;
    }

    FRC_INFO("Subscribe topic: " << topic_name.c_str());

    // ================= 创建 Subscriber =================
    auto web_command_subscriber =
        std::make_unique<custom::ChannelSubscriber<WR_GAE_WebCmds_Msg>>(
            topic_name,
            &WR_GAE_WebCmds_Msg_desc,
            PrintMsg
        );

    web_command_subscriber->InitChannel();

    // ================= 主循环保活 =================
    while (true) {
        std::this_thread::sleep_for(std::chrono::seconds(1));
    }

    return 0;
}
