#include <iostream>
#include <chrono>
#include <thread>

#include "config/BaseRobotConfig.h"
#include "utility/cxxopts.hpp"
#include "utility/tools.h"
#include "utility/logger.h"
#include "tasks/utils/mocap/ModelSwitchMsg.h"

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

    FRC_INFO("[Publisher] Starting...\n");

    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id);
    custom::ChannelPublisher<WR_GAE_ModelSwitch_Msg> pub(
        "WR/ModelSwitch", &WR_GAE_ModelSwitch_Msg_desc);
    pub.InitChannel();

    WR_GAE_ModelSwitch_Msg msg;

    FRC_INFO(
        "[Publisher] Input command:\n"
        "  0 -> LOAD_MODEL\n"
        "  1 -> KILL_MODEL\n"
        "  2 -> NONE\n"
        "  Ctrl+C to exit\n"
    );

    while (true) {
        int key = -1;
        std::cin >> key;

        switch (key) {
        case 0:
            msg.cmds = WR_GAE_ModelSwitch_LOAD_MODEL;
            break;
        case 1:
            msg.cmds = WR_GAE_ModelSwitch_KILL_MODEL;
            break;
        case 2:
            msg.cmds = WR_GAE_ModelSwitch_NONE;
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

        // 发送前打印
        std::cout << "[Publisher] Send WR_GAE_ModelSwitch_Msg:\n"
                  << "  cmds      = " << msg.cmds << "\n"
                  << "  timestamp = " << msg.timestamp << std::endl;

        pub.Write(msg);
    }

    return 0;
}
