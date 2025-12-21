#include <iostream>
#include <chrono>

#include "config/BaseRobotConfig.h"
#include "utility/cxxopts.hpp"
#include "utility/tools.h"
#include "utility/logger.h"
#include "tasks/utils/mocap/WebCmdsMsg.h"

#include "custom/robot/channel/channel_publisher.hpp"
namespace custom = alan::robot::channel;

std::shared_ptr<BaseRobotConfig> cfg = nullptr;

int main(int argc, char** argv) {
    cxxopts::Options options("publisher", "publisher info");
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

    FRC_INFO("[Publisher] Starting...");

    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id);
    custom::ChannelPublisher<WR_GAE_WebCmds_Msg> pub(
        "WR/WebCmds", &WR_GAE_WebCmds_Msg_desc);
    pub.InitChannel();

    WR_GAE_WebCmds_Msg msg;

    FRC_INFO(
        "[Publisher] Keyboard command mapping:\n"
        "  0 -> READY_POSE\n"
        "  1 -> FOLLOW_START\n"
        "  2 -> HOLD_POSITION\n"
        "  3 -> RELEASE_POSITION\n"
        "  4 -> KILL_PROGRAM\n"
        "  5 -> NONE\n"
        "  Ctrl+C to exit\n"
    );

    while (true) {
        int key = -1;
        std::cin >> key;

        switch (key) {
        case 0:
            msg.cmds = WR_GAE_WebCmds_READY_POSE;
            break;
        case 1:
            msg.cmds = WR_GAE_WebCmds_FOLLOW_START;
            break;
        case 2:
            msg.cmds = WR_GAE_WebCmds_HOLD_POSITION;
            break;
        case 3:
            msg.cmds = WR_GAE_WebCmds_RELEASE_POSITION;
            break;
        case 4:
            msg.cmds = WR_GAE_WebCmds_KILL_PROGRAM;
            break;
        case 5:
            msg.cmds = WR_GAE_WebCmds_NONE;
            break;
        default:
            FRC_WARN("[Publisher] Invalid input: " << key);
            continue;
        }

        msg.timestamp = static_cast<int32_t>(
            std::chrono::duration_cast<std::chrono::seconds>(
                std::chrono::system_clock::now().time_since_epoch()
            ).count()
        );

        std::cout << "[Publisher] Send WR_GAE_WebCmds_Msg:\n"
                  << "  cmds      = " << msg.cmds << "\n"
                  << "  timestamp = " << msg.timestamp << std::endl;

        pub.Write(msg);
    }

    return 0;
}
