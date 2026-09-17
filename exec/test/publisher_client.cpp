#include <iostream>
#include <chrono>
#include <string>
#include <csignal>
#include <atomic>

#include "config/BaseRobotConfig.h"
#include "utility/cxxopts.hpp"
#include "utility/tools.h"
#include "client/body_pose.h"
#include "client/model_heart.h"

#include "client/msg/ModelSwitchMsg.h"
#include "client/msg/SpecCmdsMsg.h"
#include "client/msg/WebCmdsMsg.h"
#if USE_CLOSEDLOOP
#include "client/msg/ModelListMsgV2.h"
#else
#include "client/msg/ModelListMsg.h"
#endif
#include "client/msg/BodyPoseMsg.h"
#include "client/msg/ModelHeartMsg.h"

#include "custom/robot/channel/channel_publisher.hpp"
namespace custom = alan::robot::channel;

std::shared_ptr<BaseRobotConfig> cfg = nullptr;
std::shared_ptr<BodyPose> body_pose = nullptr;
std::shared_ptr<ModelHeart> model_heart_ = nullptr;

std::atomic_bool stop_flag{false};

void close_all_threads(int signum) {
  FRC_INFO("[Main] Interrupted with SIGINT: " << signum);
  stop_flag.store(true);
  if(body_pose) body_pose.reset();
  if(model_heart_) model_heart_.reset();
  std::exit(0);
}

static int32_t now_sec() {
    return static_cast<int32_t>(
        std::chrono::duration_cast<std::chrono::seconds>(
            std::chrono::system_clock::now().time_since_epoch()
        ).count()
    );
}

int main(int argc, char** argv) {
    std::signal(SIGINT, close_all_threads);

    cxxopts::Options options("publisher", "combined publisher");
    tools::addCommonRobotOptions(options);

    auto result = options.parse(argc, argv);
    if (result.count("help") || !result.count("config")) {
        std::cout << options.help() << std::endl;
        return 0;
    }

    ProgramOptions opts;
    if(!tools::getCommonOpts(opts, result)) return -1;
    cfg = tools::loadConfig(result["config"].as<std::string>());
    tools::adjustConfigByOpts(cfg, opts);
    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id);

    // ===== 主选择循环 =====
    while (!stop_flag.load()) {
        std::cout
            << "\n========== Publisher Menu ==========\n"
            << "  1 -> ModelSwitch Publisher\n"
            << "  2 -> WebCmds Publisher\n"
            << "  3 -> SpecCmds Publisher\n"
            << "  4 -> ModelList Publisher\n"
            << "  5 -> BodyPose Publisher\n"
            << "  6 -> ModelHeart Publisher\n"
            << "====================================\n"
            << "Select: ";
        std::string sel;
        std::cin >> sel;

        // ================= ModelSwitch =================
        if (sel == "1") {
            custom::ChannelPublisher<WR_GAE_ModelSwitch_Msg> model_switch_pub(
                cfg->model_switch_topic, &WR_GAE_ModelSwitch_Msg_desc);
            model_switch_pub.InitChannel();

            WR_GAE_ModelSwitch_Msg msg{};
            bool model_id = false;
            bool model_name = false;
            bool model_switch = false;

            while (!stop_flag.load()) {
                if (!model_id) {
                    std::cout << " model id:";
                    std::cin >> msg.id;
                    model_id = true;
                }else if (!model_name) {
                    std::cout << " model name:";
                    std::string key;
                    std::cin >> key;
                    msg.name = strdup(key.c_str());
                    model_name = true;
                }else if (!model_switch) {
                    std::cout
                        << "[ModelSwitch] Commands:\n"
                        << "  cmds:\n"
                        << "    0 -> LOAD_MODEL\n"
                        << "    1 -> KILL_MODEL\n"
                        << "    2 -> NONE\n"
                        << "Input: ";
                    std::string key;
                    std::cin >> key;
                    // 第一阶段：设置 cmds
                    if (key == "0") {
                        msg.cmds = WR_GAE_ModelSwitch_LOAD_MODEL;
                    } else if (key == "1") {
                        msg.cmds = WR_GAE_ModelSwitch_KILL_MODEL;
                    } else if (key == "2") {
                        msg.cmds = WR_GAE_ModelSwitch_NONE;
                    } else {
                        std::cerr << "Invalid cmds input: " << key << std::endl;
                        continue;
                    }
                    model_switch = true;
                    std::cout << "[ModelSwitch] cmds set. Please input hand type." << std::endl;
                } else {
                    std::cout << "[ModelSwitch] Commands:\n"
                              << "  hand:\n"
                              << "    0 -> NOFINGER\n"
                              << "    1 -> DEX3\n"
                              << "    2 -> WUJI\n"
                              << "    3 -> RESERVE1\n"
                              << "    4 -> RESERVE2\n"
                              << "    5 -> RESERVE3\n"
                              << "    6 -> RESERVE4\n"
                              << "    7 -> RESERVE5\n"
                              << "Input: ";
                    std::string key;
                    std::cin >> key;
                    // 第二阶段：设置 hand
                    if (key == "0") {
                        msg.hand = WR_GAE_ModelSwitch_NOFINGER;
                    } else if (key == "1") {
                        msg.hand = WR_GAE_ModelSwitch_DEX3;
                    } else if (key == "2") {
                        msg.hand = WR_GAE_ModelSwitch_WUJI;
                    } else if (key == "3") {
                        msg.hand = WR_GAE_ModelSwitch_RESERVE1;
                    } else if (key == "4") {
                        msg.hand = WR_GAE_ModelSwitch_RESERVE2;
                    } else if (key == "5") {
                        msg.hand = WR_GAE_ModelSwitch_RESERVE3;
                    } else if (key == "6") {
                        msg.hand = WR_GAE_ModelSwitch_RESERVE4;
                    } else if (key == "7") {
                        msg.hand = WR_GAE_ModelSwitch_RESERVE5;
                    } else {
                        std::cerr << "[ModelSwitch] Invalid hand input: " << key << std::endl;
                        continue;
                    }

                    msg.timestamp = now_sec();

                    std::cout
                        << "[ModelSwitch] Send:\n"
                        << "  id        = " << msg.id << "\n"
                        << "  name      = " << msg.name << "\n"
                        << "  cmds      = " << msg.cmds << "\n"
                        << "  hand      = " << msg.hand << "\n"
                        << "  timestamp = " << msg.timestamp << std::endl;

                    model_switch_pub.Write(msg);

                    // 重置状态，准备下一轮
                    model_id = false;
                    model_name = false;
                    model_switch = false;
                }
            }
        }

        // ================= WebCmds =================
        else if (sel == "2") {
            custom::ChannelPublisher<WR_GAE_WebCmds_Msg> web_cmd_pub(
                cfg->web_cmds_topic, &WR_GAE_WebCmds_Msg_desc);
            web_cmd_pub.InitChannel();

            WR_GAE_WebCmds_Msg msg{};
            while (!stop_flag.load()) {
                std::cout << "[WebCmds] Commands:\n"
                          << "  0 -> READY_POSE\n"
                          << "  1 -> FOLLOW_START\n"
                          << "  2 -> HOLD_POSITION\n"
                          << "  3 -> RELEASE_POSITION\n"
                          << "  4 -> KILL_PROGRAM\n"
                          << "  5 -> NONE\n"
                          << "Input: ";

                std::string key;
                std::cin >> key;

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
                    std::cerr << "[WebCmds] Invalid input: " << key << std::endl;
                    continue;
                }

                msg.timestamp = now_sec();

                std::cout
                    << "[WebCmds] Send:\n"
                    << "  cmds      = " << msg.cmds << "\n"
                    << "  timestamp = " << msg.timestamp << std::endl;

                web_cmd_pub.Write(msg);
            }
        }

        // ================= SpecCmds =================
        else if (sel == "3") {
            custom::ChannelPublisher<WR_GAE_SpecCmds_Msg> spec_cmd_pub(
                cfg->spec_cmds_topic, &WR_GAE_SpecCmds_Msg_desc);
            spec_cmd_pub.InitChannel();

            WR_GAE_SpecCmds_Msg msg{};
            while (!stop_flag.load()) {
                std::cout << "[SpecCmds] Commands:\n"
                          << "  0 -> Stop\n"
                          << "  1 -> Crouch\n"
                          << "  2 -> Sit\n"
                          << "  3 -> NONE\n"
                          << "Input: ";
                std::string key;
                std::cin >> key;

                if (key == "0") {
                    msg.cmds = WR_GAE_SpecCmds_Stop;
                } else if (key == "1") {
                    msg.cmds = WR_GAE_SpecCmds_Crouch;
                } else if (key == "2") {
                    msg.cmds = WR_GAE_SpecCmds_Sit;
                } else if (key == "3") {
                    msg.cmds = WR_GAE_SpecCmds_NONE;
                } else {
                    std::cerr << "[SpecCmds] Invalid input: " << key << std::endl;
                    continue;
                }

                msg.timestamp = now_sec();

                std::cout
                    << "[SpecCmds] Send:\n"
                    << "  cmds      = " << msg.cmds << "\n"
                    << "  timestamp = " << msg.timestamp << std::endl;

                spec_cmd_pub.Write(msg);
            }
        }

        // ================= ModelList =================
        else if (sel == "4") {
            custom::ChannelPublisher<WR_GAE_ModelList_Msg> model_list_response_pub(
                cfg->model_list_topic, &WR_GAE_ModelList_Msg_desc);
            model_list_response_pub.InitChannel();

            while (!stop_flag.load()) {
                std::cout << "input any value";
                std::string key;
                std::cin >> key;

                WR_GAE_ModelList_Msg *msg = WR_GAE_ModelList_Msg__alloc();
                int model_count = 3;
                msg->model._length = model_count;
                msg->model._maximum = model_count;
                msg->model._release = true;
                msg->model._buffer = dds_sequence_WR_GAE_ModelList_Model_allocbuf(model_count);

                for (uint32_t i = 0; i < model_count; ++i) {
                    msg->model._buffer[i].id = 1;
                    std::string name_ = "SportModel";
                    msg->model._buffer[i].name = strdup(name_.c_str());
                    std::string version_ = "1.0.0";
                    msg->model._buffer[i].version = strdup(version_.c_str());
                    std::string description_ = "description";
                    msg->model._buffer[i].description = strdup(description_.c_str());
#if USE_CLOSEDLOOP
                    std::string bone_version = "Cyborg15v1";
                    msg->model._buffer[i].bone_version = strdup(bone_version.c_str());
#endif
                }

                for (uint32_t i = 0; i < msg->model._length; ++i) {
                    std::cout << "Model id: " << msg->model._buffer[i].id
                            << ", name: " << msg->model._buffer[i].name
                            << ", version " << msg->model._buffer[i].version
#if USE_CLOSEDLOOP
                            << ", bone_version " << msg->model._buffer[i].bone_version 
#endif
                            << std::endl;
                }

                model_list_response_pub.Write(*msg);

                sleep(1);
                for (uint32_t i = 0; i < msg->model._length; ++i) {
                    free(msg->model._buffer[i].name);
                    free(msg->model._buffer[i].version);
                    free(msg->model._buffer[i].description);
#if USE_CLOSEDLOOP
                    free(msg->model._buffer[i].bone_version);
#endif
                }
                free(msg->model._buffer);
                free(msg);
            }
        }
        else if (sel == "5") {
                std::cout << "[BodyPose] Commands:\n"
                          << "  0 -> PubBodyPose\n"
                          << "  1 -> PubRobot15MocapMsgV1\n"
                          << "  2 -> PubRobot15MocapMsgV2\n"
                          << "  3 -> PubRobot23MocapMsgV2\n"
                          << "Input: ";
                std::string key;
                std::cin >> key;

                body_pose = std::make_shared<BodyPose>(cfg);
                if (key == "0") {
                    body_pose->startPubBodyPose();
                } else if (key == "1") {
                    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id);
                    custom::ChannelPublisher<MocapUE_Msg> pub(cfg->mocap_ue5_topic, &MocapUE_Msg_desc);
                    pub.InitChannel();
                    while (!stop_flag.load()) {
                        MocapUE_Msg mocap_ue_msg_;
                        mocap_ue_msg_ = body_pose->getRobot15MocapMsgV1();
                        pub.Write(mocap_ue_msg_);
                        std::this_thread::sleep_for(std::chrono::milliseconds(10));
                    }
                } else if (key == "2") {
                    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id);
                    custom::ChannelPublisher<MocapUE_MsgV2> pub(cfg->mocap_ue5_topic, &MocapUE_MsgV2_desc);
                    pub.InitChannel();
                    while (!stop_flag.load()) {
                        MocapUE_MsgV2 mocap_ue_msg_v2_;
                        mocap_ue_msg_v2_ = body_pose->getRobot15MocapMsgV2();
                        pub.Write(mocap_ue_msg_v2_);
                        std::this_thread::sleep_for(std::chrono::milliseconds(10));
                    }
                } else if (key == "3") {
                    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id);
                    custom::ChannelPublisher<MocapUE_MsgV2> pub(cfg->mocap_ue5_topic, &MocapUE_MsgV2_desc);
                    pub.InitChannel();
                    while (!stop_flag.load()) {
                        MocapUE_MsgV2 mocap_ue_msg_v2_;
                        mocap_ue_msg_v2_ = body_pose->getRobot23MocapMsgV2();
                        pub.Write(mocap_ue_msg_v2_);
                        std::this_thread::sleep_for(std::chrono::milliseconds(10));
                    }
                } else {
                    std::cerr << "[BodyPose] Invalid input: " << key << std::endl;
                    return 0;
                }

            while (!stop_flag.load()) { std::this_thread::sleep_for(std::chrono::seconds(1)); }
        }
        else if (sel == "6") {
            model_heart_ = std::make_shared<ModelHeart>(cfg);
            while (!stop_flag.load()) { std::this_thread::sleep_for(std::chrono::seconds(1)); }
        }
        else {
            std::cerr << "[Publisher] Unknown selection: " << sel << std::endl;
        }
    }
    return 0;
}
