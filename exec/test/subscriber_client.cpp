#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <chrono>

#include "config/BaseRobotConfig.h"
#include "utility/cxxopts.hpp"
#include "utility/tools.h"

#include "tasks/utils/mocap/BodyPoseMsg.h"
#include "tasks/utils/mocap/InfInfoMsg.h"
#include "tasks/utils/mocap/LogGAEMsg.h"
#include "tasks/utils/mocap/ModelSwitchMsg.h"
#include "tasks/utils/mocap/WebCmdsMsg.h"

#include "custom/robot/channel/channel_subscriber.hpp"

namespace custom = alan::robot::channel;

std::shared_ptr<BaseRobotConfig> cfg;

/* ================= 回调函数 ================= */

void PrintBodyPose(const WR_GAE_BodyPoseMsg& msg) {
    std::cout << "====== [BodyPose] ======\n";
    for (int i = 0; i < 45; ++i) {
        std::cout << msg.xyz[i] << " ";
        if ((i + 1) % 3 == 0) std::cout << "\n";
    }
    std::cout << "timestamp: " << msg.timestamp << "\n";
}

void PrintInfInfo(const WR_GAE_InfInfo_Msg& msg) {
    std::cout << "====== [InfInfo] ======\n";
    std::cout << "latency: " << msg.latency << "\n";
    std::cout << "stddev : " << msg.stddev << "\n";
    std::cout << "timestamp: " << msg.timestamp << "\n";
}

void PrintLogGAE(const WR_GAE_LogGAE_Msg& msg) {
    std::cout << "====== [LogGAE] ======\n";
    std::cout << "level: " << msg.level << "\n";
    std::cout << msg.log_info << "\n";
    std::cout << "timestamp: " << msg.timestamp << "\n";
}

void PrintModelSwitch(const WR_GAE_ModelSwitch_Msg& msg) {
    std::cout << "====== [ModelSwitch / Response] ======\n";
    std::cout << "cmds: " << msg.cmds << "\n";
    std::cout << "timestamp: " << msg.timestamp << "\n";
}

void PrintWebCmds(const WR_GAE_WebCmds_Msg& msg) {
    std::cout << "====== [WebCmds / Response] ======\n";
    std::cout << "cmds: " << msg.cmds << "\n";
    std::cout << "timestamp: " << msg.timestamp << "\n";
}

/* ================= 主程序 ================= */

int main(int argc, char** argv) {
    cxxopts::Options options("subscriber_one", "Single subscriber tool");
    options.add_options()
        ("c,config", "Config name (e.g., g1_eman)", cxxopts::value<std::string>())
        ("h,help", "Help");

    auto result = options.parse(argc, argv);
    if (result.count("help") || !result.count("config")) {
        std::cout << options.help() << std::endl;
        return 0;
    }

    cfg = tools::loadConfig(result["config"].as<std::string>());

    /* ===== 初始化 DDS ===== */
    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id);

    /* ===== 一级选择 ===== */
    std::cout << "===== Select Subscriber =====\n";
    std::cout << "1 -> WR/BodyPose\n";
    std::cout << "2 -> WR/InfInfo\n";
    std::cout << "3 -> WR/LogGAE\n";
    std::cout << "4 -> WR/ModelSwitch / ModelResponse\n";
    std::cout << "5 -> WR/WebCmds / CmdsResponse\n";
    std::cout << "Input: ";

    std::string choice;
    std::cin >> choice;

    /* ===== 创建 Subscriber（一次）===== */
    if (choice == "1") {
        auto sub = std::make_unique<
            custom::ChannelSubscriber<WR_GAE_BodyPoseMsg>>(
            "WR/BodyPose",
            &WR_GAE_BodyPoseMsg_desc,
            PrintBodyPose
        );
        sub->InitChannel();
    }
    else if (choice == "2") {
        auto sub = std::make_unique<
            custom::ChannelSubscriber<WR_GAE_InfInfo_Msg>>(
            "WR/InfInfo",
            &WR_GAE_InfInfo_Msg_desc,
            PrintInfInfo
        );
        sub->InitChannel();
    }
    else if (choice == "3") {
        auto sub = std::make_unique<
            custom::ChannelSubscriber<WR_GAE_LogGAE_Msg>>(
            "WR/LogGAE",
            &WR_GAE_LogGAE_Msg_desc,
            PrintLogGAE
        );
        sub->InitChannel();
    }
    else if (choice == "4") {
        std::cout << "Select topic:\n";
        std::cout << "  0 -> WR/ModelSwitch\n";
        std::cout << "  1 -> WR/ModelResponse\n";
        std::cout << "Input: ";

        int sub_choice = -1;
        std::cin >> sub_choice;

        std::string topic =
            (sub_choice == 0) ? "WR/ModelSwitch" :
            (sub_choice == 1) ? "WR/ModelResponse" : "";

        if (topic.empty()) {
            std::cerr << "Invalid input\n";
            return -1;
        }

        auto sub = std::make_unique<
            custom::ChannelSubscriber<WR_GAE_ModelSwitch_Msg>>(
            topic,
            &WR_GAE_ModelSwitch_Msg_desc,
            PrintModelSwitch
        );
        sub->InitChannel();
    }
    else if (choice == "5") {
        std::cout << "Select topic:\n";
        std::cout << "  0 -> WR/WebCmds\n";
        std::cout << "  1 -> WR/CmdsResponse\n";
        std::cout << "Input: ";

        int sub_choice = -1;
        std::cin >> sub_choice;

        std::string topic =
            (sub_choice == 0) ? "WR/WebCmds" :
            (sub_choice == 1) ? "WR/CmdsResponse" : "";

        if (topic.empty()) {
            std::cerr << "Invalid input\n";
            return -1;
        }

        auto sub = std::make_unique<
            custom::ChannelSubscriber<WR_GAE_WebCmds_Msg>>(
            topic,
            &WR_GAE_WebCmds_Msg_desc,
            PrintWebCmds
        );
        sub->InitChannel();
    }
    else {
        std::cerr << "Invalid input\n";
        return -1;
    }

    std::cout << "Subscriber started. Press Ctrl+C to exit.\n";

    /* ===== 保活主线程 ===== */
    while (true) {
        std::this_thread::sleep_for(std::chrono::seconds(1));
    }

    return 0;
}
