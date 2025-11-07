#include <iostream>
#include <chrono>
#include <thread>
#include "config/BaseRobotConfig.h"
#include "utility/cxxopts.hpp"
#include "tasks/utils/mocap/BodyPositionsMsg.h"
#include "utility/tools.h"

#include "wlrobot/robot/channel/channel_subscriber.hpp"
namespace custom = wlrobot::robot::channel;

std::shared_ptr<BaseRobotConfig> cfg = nullptr;

// =============== 回调函数 ===============
void PrintBodyPositionsMsg(const BodyPositions_Msg& msg) {
    std::cout << "====== [Subscriber] Got BodyPositionsMsg ======\n";

    std::cout << "xyz (15): " << std::endl;
    for (int i = 0; i < 45; ++i) {
        std::cout << msg.xyz[i] << " ";
        if ((i + 1) % 3 == 0) std::cout << std::endl; // 每三个数换行
    }

    std::cout << "wxyz (4): " << std::endl;
    for (int i = 0; i < 4; ++i) { std::cout << msg.wxyz[i] << " ";} 
    std::cout << std::endl; 

    std::cout << "q (29): " << std::endl;
    for (int i = 0; i < 29; ++i) { std::cout << msg.q[i] << std::endl;}
    
    std::cout << "timestamp: " << msg.timestamp << std::endl;
    std::cout << "========================================\n";
}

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

    // 初始化 Factory
    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id);

    // 创建 Subscriber（回调打印消息）
    custom::ChannelSubscriber<BodyPositions_Msg> sub(
        "BodyPositionsTopic",
        &BodyPositions_Msg_desc,
        PrintBodyPositionsMsg
    );
    sub.InitChannel();

    // 主循环只需防止进程退出
    while (true) {
        std::this_thread::sleep_for(std::chrono::seconds(1));
    }

    return 0;
}

