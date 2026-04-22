#include <iostream>
#include <chrono>
#include <thread>
#include "config/BaseRobotConfig.h"
#include "utility/cxxopts.hpp"
#include "tasks/utils/mocap/BodyPoseMsg.h"
#include "utility/tools.h"

#include "custom/robot/channel/channel_subscriber.hpp"
namespace custom = alan::robot::channel;

std::shared_ptr<BaseRobotConfig> cfg = nullptr;

// =============== 回调函数 ===============
void PrintBodyPoseMsg(const WR_GAE_BodyPose_Msg& msg) {
    std::cout << "====== [Subscriber] Got WR_GAE_BodyPoseMsg ======\n";

    std::cout << "qpos (29): " << std::endl;
    for (int i = 0; i < 29; ++i) {
        std::cout << msg.qpos[i] << " ";
    }
    std::cout << std::endl;

    std::cout << "xpos (29 * 3): " << std::endl;
    for (int i = 0; i < 29 * 3; ++i) {
        std::cout << msg.xpos[i] << " ";
        if ((i + 1) % 3 == 0) std::cout << std::endl; // 每三个数换行
    }

    std::cout << "xquat (29 * 4): " << std::endl;
    for (int i = 0; i < 29 * 4; ++i) { 
        std::cout << msg.xquat[i] << " ";
        if ((i + 1) % 4 == 0) std::cout << std::endl; // 每三个数换行
    }

    std::cout << "rootquat (4): " << std::endl;
    for (int i = 0; i < 4; ++i) { std::cout << msg.rootquat[i] << " ";} 
    std::cout << std::endl; 
    
    std::cout << "timestamp: " << msg.timestamp << std::endl;
    std::cout << "========================================\n";
}

int main(int argc, char** argv) {
    cxxopts::Options options("subscriber_BodyPos", "Subscribed to G1's body posture data.");
    tools::addCommonRobotOptions(options);
    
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
    custom::ChannelSubscriber<WR_GAE_BodyPose_Msg> sub(
        cfg->body_pose_topic,
        &WR_GAE_BodyPose_Msg_desc,
        PrintBodyPoseMsg
    );
    sub.InitChannel();

    // 主循环只需防止进程退出
    while (true) {
        std::this_thread::sleep_for(std::chrono::seconds(1));
    }

    return 0;
}

