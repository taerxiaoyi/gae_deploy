#include <iostream>
#include <chrono>
#include <thread>
#include "config/BaseRobotConfig.h"
#include "utility/cxxopts.hpp"
#include "tasks/utils/mocap/MocapUEG1Msg.h"
#include "utility/tools.h"

#define LOG_USE_COLOR 1
#define LOG_USE_PREFIX 1
#include "utility/logger.h"

#include "wlrobot/robot/channel/channel_subscriber.hpp"
namespace custom = wlrobot::robot::channel;

std::shared_ptr<BaseRobotConfig> cfg = nullptr;

// =============== 回调函数 ===============
void OnMocapUEG1Msg(const MocapUEG1Data_MocapUEG1Msg& msg) {
    FRC_INFO("====== [Subscriber] Got MocapUEG1Data_MocapUEG1Msg ======");
    std::cout << "fps: " << msg.fps << std::endl;
    std::cout << "timestamp: " << msg.timestamp << std::endl;

    std::cout << "xyz (45): [";
    for (int i = 0; i < 20; ++i) std::cout << msg.xyz[i] << (i < 19 ? ", " : "]\n");

    std::cout << "wxyz (60): [";
    for (int i = 0; i < 20; ++i) std::cout << msg.wxyz[i] << (i < 19 ? ", " : "]\n");

    std::cout << "fingers (15): [";
    for (int i = 0; i < 14; ++i) std::cout << msg.fingers[i] << (i < 13 ? ", " : "]\n");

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
    custom::ChannelSubscriber<MocapUEG1Data_MocapUEG1Msg> sub(
        cfg->mocap_ue5_topic,
        &MocapUEG1Data_MocapUEG1Msg_desc,
        OnMocapUEG1Msg
    );
    sub.InitChannel();

    // 主循环只需防止进程退出
    while (true) {
        std::this_thread::sleep_for(std::chrono::seconds(1));
    }

    return 0;
}

