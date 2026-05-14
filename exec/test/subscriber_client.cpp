#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <chrono>

#include "config/BaseRobotConfig.h"
#include "utility/cxxopts.hpp"
#include "utility/tools.h"

#include "client/msg/FaultCodeMsg.h"
#include "client/msg/InferenceMsg.h"
#include "client/msg/LogGAEMsg.h"
#include "client/msg/ModelSwitchMsg.h"
#include "client/msg/ModelListMsg.h"
#include "client/msg/SpecCmdsMsg.h"
#include "client/msg/WebCmdsMsg.h"
#include "client/msg/BodyPoseMsg.h"
#include "client/msg/ModelHeartMsg.h"

#include "custom/robot/channel/channel_subscriber.hpp"

namespace custom = alan::robot::channel;

std::shared_ptr<BaseRobotConfig> cfg;

/* ================= 回调函数 ================= */

void PrintInference(const WR_GAE_Inference_Msg& msg) {
    std::cout << "====== [Inference] ======\n";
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
    std::cout << "id: "   << msg.id << "\n";
    std::cout << "name: " << msg.name << "\n";
    std::cout << "cmds: " << msg.cmds << "\n";
    std::cout << "hand: " << msg.hand << "\n";
    std::cout << "timestamp: " << msg.timestamp << "\n";
}

void PrintWebCmds(const WR_GAE_WebCmds_Msg& msg) {
    std::cout << "====== [WebCmds / Response] ======\n";
    std::cout << "cmds: " << msg.cmds << "\n";
    std::cout << "timestamp: " << msg.timestamp << "\n";
}

void PrintSpecCmds(const WR_GAE_SpecCmds_Msg& msg) {
    std::cout << "====== [SpecCmds / Response] ======\n";
    std::cout << "cmds: " << msg.cmds << "\n";
    std::cout << "timestamp: " << msg.timestamp << "\n";
}

void PrintModelList(const WR_GAE_ModelList_Msg& msg) {
    std::cout << "====== [GetRobotModels / Response] ======\n";
    for (uint32_t i = 0; i < msg.model._length; ++i) {
        const WR_GAE_ModelList_Model& m = msg.model._buffer[i];
        std::cout << "id: " << m.id 
                  << ", name: " << (m.name ? m.name : "") 
                  << ", version: " << (m.version ? m.version : "") 
                  << ", description: " << (m.description ? m.description : "") 
                  << "\n";
    }
}

void PrintFaultCode(const WR_GAE_FaultCode_Msg& msg) {
    std::cout << "====== [FaultCode] ======\n";
    std::cout << "level    : " << (msg.level ? msg.level : 0) << "\n";
    std::cout << "code     : " << msg.code << "\n";
    std::cout << "reserve  : " << static_cast<int>(msg.reserve) << "\n";
}

void PrintBodyPose(const WR_GAE_BodyPose_Msg& msg) {
    std::cout << "====== [Subscriber] Got WR_GAE_BodyPoseMsg ======" << std::endl;

    // fps
    std::cout << "fps: " << msg.fps << std::endl;

    // robot info
    std::cout << "robot_id: " << msg.robot_id << std::endl;
    std::cout << "robot_joint_num: " << msg.robot_joint_num << std::endl;

    // robot qpos
    std::cout << "robot_qpos (" << msg.robot_joint_num << "):" << std::endl;
    for (int i = 0; i < msg.robot_joint_num; ++i) {
        std::cout << msg.robot_qpos[i] << " ";
    }
    std::cout << std::endl;

    // robot xpos
    std::cout << "robot_xpos (" << msg.robot_joint_num << " * 3):" << std::endl;
    for (int i = 0; i < msg.robot_joint_num * 3; ++i) {
        std::cout << msg.robot_xpos[i] << " ";

        if ((i + 1) % 3 == 0) {
            std::cout << std::endl;
        }
    }

    // robot xquat
    std::cout << "robot_xquat (" << msg.robot_joint_num << " * 4):" << std::endl;
    for (int i = 0; i < msg.robot_joint_num * 4; ++i) {
        std::cout << msg.robot_xquat[i] << " ";

        if ((i + 1) % 4 == 0) {
            std::cout << std::endl;
        }
    }

    // robot rootquat
    std::cout << "robot_rootquat (4):" << std::endl;
    for (int i = 0; i < 4; ++i) {
        std::cout << msg.robot_rootquat[i] << " ";
    }
    std::cout << std::endl;

    // hand info
    std::cout << "hand_id: " << msg.hand_id << std::endl;
    std::cout << "hand_joint_num: " << msg.hand_joint_num << std::endl;

    // hand qpos
    std::cout << "hand_qpos (" << msg.hand_joint_num << "):" << std::endl;
    for (int i = 0; i < msg.hand_joint_num; ++i) {
        std::cout << msg.hand_qpos[i] << " ";
    }
    std::cout << std::endl;

    // reserve
    std::cout << "reserve (100):" << std::endl;
    for (int i = 0; i < 100; ++i) {
        std::cout << msg.reserve[i] << " ";

        if ((i + 1) % 10 == 0) {
            std::cout << std::endl;
        }
    }

    // timestamp
    std::cout << "timestamp: " << msg.timestamp << std::endl;

    std::cout << "=================================================" << std::endl;
}

void PrintModelHeart(const WR_GAE_ModelHeart_Msg& msg) {
    std::cout << "====== [ModelHeart] ======\n";
    std::cout << "heart: " << msg.heart << "\n";
    std::cout << "timestamp: " << msg.timestamp << "\n";
}

/* ================= 主程序 ================= */

int main(int argc, char** argv) {
    cxxopts::Options options("subscriber_one", "Single subscriber tool");
    tools::addCommonRobotOptions(options);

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
    std::cout << "1 -> Inference\n";
    std::cout << "2 -> LogGAE\n";
    std::cout << "3 -> ModelSwitch / Response\n";
    std::cout << "4 -> WebCmds / Response\n";
    std::cout << "5 -> SpecCmds / Response\n";
    std::cout << "6 -> GetRobotModels / Response\n";
    std::cout << "7 -> FaultCode\n";
    std::cout << "8 -> BodyPose\n";
    std::cout << "9 -> ModelHeart\n";
    std::cout << "Input: ";

    std::string choice;
    std::cin >> choice;

    /* ===== 创建 Subscriber（一次）===== */
    if (choice == "1") {
        auto sub = std::make_unique<
            custom::ChannelSubscriber<WR_GAE_Inference_Msg>>(
            cfg->inference_topic,
            &WR_GAE_Inference_Msg_desc,
            PrintInference
        );
        sub->InitChannel();
    }
    else if (choice == "2") {
        auto sub = std::make_unique<
            custom::ChannelSubscriber<WR_GAE_LogGAE_Msg>>(
            cfg->log_gae_topic,
            &WR_GAE_LogGAE_Msg_desc,
            PrintLogGAE
        );
        sub->InitChannel();
    }
    else if (choice == "3") {
        std::cout << "Select topic:\n";
        std::cout << "  0 -> " << cfg->model_switch_topic << "\n";
        std::cout << "  1 -> " << cfg->model_switch_response_topic << "\n";
        std::cout << "Input: ";

        int sub_choice = -1;
        std::cin >> sub_choice;

        std::string topic =
            (sub_choice == 0) ? cfg->model_switch_topic :
            (sub_choice == 1) ? cfg->model_switch_response_topic : "";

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
    else if (choice == "4") {
        std::cout << "Select topic:\n";
        std::cout << "  0 -> " << cfg->web_cmds_topic << "\n";
        std::cout << "  1 -> " << cfg->web_cmds_response_topic << "\n";
        std::cout << "Input: ";

        int sub_choice = -1;
        std::cin >> sub_choice;

        std::string topic =
            (sub_choice == 0) ? cfg->web_cmds_topic :
            (sub_choice == 1) ? cfg->web_cmds_response_topic : "";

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
    else if (choice == "5") {
        std::cout << "Select topic:\n";
        std::cout << "  0 -> " << cfg->spec_cmds_topic << "\n";
        std::cout << "  1 -> " << cfg->spec_cmds_response_topic << "\n";
        std::cout << "Input: ";

        int sub_choice = -1;
        std::cin >> sub_choice;

        std::string topic =
            (sub_choice == 0) ? cfg->spec_cmds_topic :
            (sub_choice == 1) ? cfg->spec_cmds_response_topic : "";

        if (topic.empty()) {
            std::cerr << "Invalid input\n";
            return -1;
        }

        auto sub = std::make_unique<
            custom::ChannelSubscriber<WR_GAE_SpecCmds_Msg>>(
            topic,
            &WR_GAE_SpecCmds_Msg_desc,
            PrintSpecCmds
        );
        sub->InitChannel();
    }    
    else if (choice == "6") {
        std::cout << "Select topic:\n";
        std::cout << "  0 -> " << cfg->model_list_topic << "\n";
        std::cout << "  1 -> " << cfg->model_list_response_topic << "\n";
        std::cout << "Input: ";

        int sub_choice = -1;
        std::cin >> sub_choice;

        std::string topic =
            (sub_choice == 0) ? cfg->model_list_topic :
            (sub_choice == 1) ? cfg->model_list_response_topic : "";

        if (topic.empty()) {
            std::cerr << "Invalid input\n";
            return -1;
        }

        auto sub = std::make_unique<
            custom::ChannelSubscriber<WR_GAE_ModelList_Msg>>(
            topic,
            &WR_GAE_ModelList_Msg_desc,
            PrintModelList
        );
        sub->InitChannel();
    }
    else if (choice == "7") {
        auto sub = std::make_unique<
            custom::ChannelSubscriber<WR_GAE_FaultCode_Msg>>(
            cfg->fault_code_topic,
            &WR_GAE_FaultCode_Msg_desc,
            PrintFaultCode
        );
        sub->InitChannel();
    }
    else if (choice == "8") {
        auto sub = std::make_unique<
            custom::ChannelSubscriber<WR_GAE_BodyPose_Msg>>(
            cfg->body_pose_topic,
            &WR_GAE_BodyPose_Msg_desc,
            PrintBodyPose
        );
        sub->InitChannel();
    }
    else if (choice == "9") {
        auto sub = std::make_unique<
            custom::ChannelSubscriber<WR_GAE_ModelHeart_Msg>>(
            cfg->model_heart_topic,
            &WR_GAE_ModelHeart_Msg_desc,
            PrintModelHeart
        );
        sub->InitChannel();
    }
    else {
        std::cerr << "Invalid input\n";
        return -1;
    }

    std::cout << "Subscriber started. Press Ctrl+C to exit.\n";

    /* ===== 保活主线程 ===== */
    while (true) { std::this_thread::sleep_for(std::chrono::seconds(1)); }

    return 0;
}
