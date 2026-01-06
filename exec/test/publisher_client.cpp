#include <iostream>
#include <chrono>
#include <string>

#include "config/BaseRobotConfig.h"
#include "utility/cxxopts.hpp"
#include "utility/tools.h"
#include "utility/logger.h"

#include "client/msg/ModelSwitchMsg.h"
#include "client/msg/SpecCmdsMsg.h"
#include "client/msg/WebCmdsMsg.h"

#include "custom/robot/channel/channel_publisher.hpp"
namespace custom = alan::robot::channel;

std::shared_ptr<BaseRobotConfig> cfg = nullptr;

static int32_t now_sec() {
    return static_cast<int32_t>(
        std::chrono::duration_cast<std::chrono::seconds>(
            std::chrono::system_clock::now().time_since_epoch()
        ).count()
    );
}

int main(int argc, char** argv) {
    cxxopts::Options options("publisher", "combined publisher");
    options.add_options()
        ("c,config", "Config name (e.g., g1_eman)", cxxopts::value<std::string>())
        ("h,help", "Print usage");

    auto result = options.parse(argc, argv);
    if (result.count("help") || !result.count("config")) {
        std::cout << options.help() << std::endl;
        return 0;
    }

    cfg = tools::loadConfig(result["config"].as<std::string>());

    FRC_INFO("[Publisher] Starting...");

    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id);

    // ===== 创建两个 Publisher =====
    custom::ChannelPublisher<WR_GAE_ModelSwitch_Msg> model_pub(
        cfg->model_switch_topic, &WR_GAE_ModelSwitch_Msg_desc);
    model_pub.InitChannel();

    custom::ChannelPublisher<WR_GAE_WebCmds_Msg> web_pub(
        cfg->web_cmds_topic, &WR_GAE_WebCmds_Msg_desc);
    web_pub.InitChannel();

    custom::ChannelPublisher<WR_GAE_SpecCmds_Msg> spec_pub(
        cfg->spec_cmds_topic, &WR_GAE_SpecCmds_Msg_desc);
    spec_pub.InitChannel();

    // ===== 主选择循环 =====
    while (true) {
        std::cout
            << "\n========== Publisher Menu ==========\n"
            << "  1 -> ModelSwitch Publisher\n"
            << "  2 -> WebCmds Publisher\n"
            << "  3 -> SpecCmds Publisher\n"
            << "  q -> Quit\n"
            << "====================================\n"
            << "Select: ";

        std::string sel;
        std::cin >> sel;

        if (sel == "q") {
            FRC_INFO("[Publisher] Quit.");
            break;
        }

        // ================= ModelSwitch =================
        if (sel == "1") {
            FRC_INFO(
                "[ModelSwitch] Commands:\n"
                "  0 -> LOAD_MODEL\n"
                "  1 -> KILL_MODEL\n"
                "  2 -> NONE\n"
                "  b -> Back\n"
                "  q -> Quit\n"
            );

            WR_GAE_ModelSwitch_Msg msg{};

            while (true) {
                std::string key;
                std::cin >> key;

                if (key == "b") {
                    break;
                }
                if (key == "q") {
                    return 0;
                }

                if (key == "0") {
                    msg.cmds = WR_GAE_ModelSwitch_LOAD_MODEL;
                } else if (key == "1") {
                    msg.cmds = WR_GAE_ModelSwitch_KILL_MODEL;
                } else if (key == "2") {
                    msg.cmds = WR_GAE_ModelSwitch_NONE;
                } else {
                    FRC_WARN("[ModelSwitch] Invalid input: " << key);
                    continue;
                }

                msg.timestamp = now_sec();

                std::cout
                    << "[ModelSwitch] Send:\n"
                    << "  cmds      = " << msg.cmds << "\n"
                    << "  timestamp = " << msg.timestamp << std::endl;

                model_pub.Write(msg);
            }
        }

        // ================= WebCmds =================
        else if (sel == "2") {
            FRC_INFO(
                "[WebCmds] Commands:\n"
                "  0 -> READY_POSE\n"
                "  1 -> FOLLOW_START\n"
                "  2 -> HOLD_POSITION\n"
                "  3 -> RELEASE_POSITION\n"
                "  4 -> KILL_PROGRAM\n"
                "  5 -> NONE\n"
                "  b -> Back\n"
                "  q -> Quit\n"
            );

            WR_GAE_WebCmds_Msg msg{};

            while (true) {
                std::string key;
                std::cin >> key;

                if (key == "b") {
                    break;
                }
                if (key == "q") {
                    return 0;
                }

                if (key == "0") {
                    msg.cmds = WR_GAE_WebCmds_READY_POSE;
                } else if (key == "1") {
                    msg.cmds = WR_GAE_WebCmds_FOLLOW_START;
                } else if (key == "2") {
                    msg.cmds = WR_GAE_WebCmds_HOLD_POSITION;
                } else if (key == "3") {
                    msg.cmds = WR_GAE_WebCmds_RELEASE_POSITION;
                } else if (key == "4") {
                    msg.cmds = WR_GAE_WebCmds_KILL_PROGRAM;
                } else if (key == "5") {
                    msg.cmds = WR_GAE_WebCmds_NONE;
                } else {
                    FRC_WARN("[WebCmds] Invalid input: " << key);
                    continue;
                }

                msg.timestamp = now_sec();

                std::cout
                    << "[WebCmds] Send:\n"
                    << "  cmds      = " << msg.cmds << "\n"
                    << "  timestamp = " << msg.timestamp << std::endl;

                web_pub.Write(msg);
            }
        }

        // ================= SpecCmds =================
        else if (sel == "3") {
            FRC_INFO(
                "[SpecCmds] Commands:\n"
                "  0 -> EStop\n"
                "  1 -> NONE\n"
                "  b -> Back\n"
                "  q -> Quit\n"
            );

            WR_GAE_SpecCmds_Msg msg{};

            while (true) {
                std::string key;
                std::cin >> key;

                if (key == "b") {
                    break;
                }
                if (key == "q") {
                    return 0;
                }

                if (key == "0") {
                    msg.cmds = WR_GAE_SpecCmds_EStop;
                } else if (key == "1") {
                    msg.cmds = WR_GAE_SpecCmds_NONE;
                } else {
                    FRC_WARN("[SpecCmds] Invalid input: " << key);
                    continue;
                }

                msg.timestamp = now_sec();

                std::cout
                    << "[SpecCmds] Send:\n"
                    << "  cmds      = " << msg.cmds << "\n"
                    << "  timestamp = " << msg.timestamp << std::endl;

                spec_pub.Write(msg);
            }
        }
        else {
            FRC_WARN("[Publisher] Unknown selection: " << sel);
        }
    }

    return 0;
}
