#include <iostream>
#include <iomanip>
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
#if USE_CLOSEDLOOP
#include "client/msg/ModelListMsgV2.h"
#else
#include "client/msg/ModelListMsg.h"
#endif
#include "client/msg/SpecCmdsMsg.h"
#include "client/msg/WebCmdsMsg.h"
#include "client/msg/BodyPoseMsg.h"
#include "client/msg/ModelHeartMsg.h"

#include "custom/robot/channel/channel_subscriber.hpp"

namespace custom = alan::robot::channel;

std::shared_ptr<BaseRobotConfig> cfg;

/* ================= 回调函数 ================= */

void PrintInference(const WR_GAE_Inference_Msg& msg) {
    std::cout << "====== [InferenceMsg] ======\n";
    std::cout << "latency: " << msg.latency << "\n";
    std::cout << "stddev : " << msg.stddev << "\n";
    std::cout << "timestamp: " << msg.timestamp << "\n";
}

void PrintLogGAE(const WR_GAE_LogGAE_Msg& msg) {
    std::cout << "====== [LogGAEMsg] ======\n";
    std::cout << "level: " << msg.level << "\n";
    std::cout << msg.log_info << "\n";
    std::cout << "timestamp: " << msg.timestamp << "\n";
}

void PrintModelSwitch(const WR_GAE_ModelSwitch_Msg& msg) {
    std::cout << "====== [ModelSwitchMsg] ======\n";
    std::cout << "id: "   << msg.id << "\n";
    std::cout << "name: " << msg.name << "\n";
    std::cout << "cmds: " << msg.cmds << "\n";
    std::cout << "hand: " << msg.hand << "\n";
    std::cout << "timestamp: " << msg.timestamp << "\n";
}

void PrintWebCmds(const WR_GAE_WebCmds_Msg& msg) {
    std::cout << "====== [WebCmdsMsg] ======\n";
    std::cout << "cmds: " << msg.cmds << "\n";
    std::cout << "timestamp: " << msg.timestamp << "\n";
}

void PrintSpecCmds(const WR_GAE_SpecCmds_Msg& msg) {
    std::cout << "====== [SpecCmdsMsg] ======\n";
    std::cout << "cmds: " << msg.cmds << "\n";
    std::cout << "timestamp: " << msg.timestamp << "\n";
}

void PrintModelList(const WR_GAE_ModelList_Msg& msg) {
    std::cout << "====== [ModelListMsg] ======\n";
    for (uint32_t i = 0; i < msg.model._length; ++i) {
        const WR_GAE_ModelList_Model& m = msg.model._buffer[i];
        std::cout << "id: " << m.id 
                  << ", name: " << (m.name ? m.name : "") 
                  << ", version: " << (m.version ? m.version : "") 
                  << ", description: " << (m.description ? m.description : "") 
#if USE_CLOSEDLOOP
                  << ", bone_version: " << (m.bone_version ? m.bone_version : "") 
#endif
                  << "\n";
    }
}

void PrintFaultCode(const WR_GAE_FaultCode_Msg& msg) {
    std::cout << "====== [FaultCodeMsg] ======\n";
    std::cout << "level    : " << (msg.level ? msg.level : 0) << "\n";
    std::cout << "code     : " << msg.code << "\n";
    std::cout << "reserve  : " << static_cast<int>(msg.reserve) << "\n";
}

void PrintBodyPose(const WR_GAE_BodyPose_Msg& msg) {
    std::cout << "====== [BodyPoseMsg] ======\n";

    std::cout << "fps: " << msg.fps << std::endl;
    std::cout << "robot_id: " << msg.robot_id << std::endl;
    std::cout << "robot_joint_num: " << msg.robot_joint_num << std::endl;

    // ===== robot_qpos =====
    std::cout << "robot_qpos (" << msg.robot_joint_num << "):\n";
    std::cout << std::fixed << std::setprecision(4);

    for (int i = 0; i < msg.robot_joint_num; ++i) {
        std::cout << std::setw(10) << msg.robot_qpos[i] << " ";
    }
    std::cout << "\n";

    // ===== robot_xpos =====
    std::cout << "robot_xpos (" << msg.robot_joint_num << " * 3):\n";
    for (int i = 0; i < msg.robot_joint_num * 3; ++i) {
        std::cout << std::setw(10) << msg.robot_xpos[i] << " ";
        if ((i + 1) % 3 == 0) std::cout << "\n";
    }

    // ===== robot_xquat =====
    std::cout << "robot_xquat (" << msg.robot_joint_num << " * 4):\n";
    for (int i = 0; i < msg.robot_joint_num * 4; ++i) {
        std::cout << std::setw(10) << msg.robot_xquat[i] << " ";
        if ((i + 1) % 4 == 0) std::cout << "\n";
    }

    // ===== robot_rootquat =====
    std::cout << "robot_rootquat (4):\n";
    for (int i = 0; i < 4; ++i) {
        std::cout << std::setw(10) << msg.robot_rootquat[i] << " ";
    }
    std::cout << "\n";

    // Convert robot_rootquat to Roll, Pitch, Yaw
    Eigen::Quaternionf q(
        msg.robot_rootquat[0],  // w
        msg.robot_rootquat[1],  // x
        msg.robot_rootquat[2],  // y
        msg.robot_rootquat[3]   // z
    );
    float w = q.w();
    float x = q.x();
    float y = q.y();
    float z = q.z();
    // Roll (x-axis rotation)
    float roll = std::atan2(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y) );
    // Pitch (y-axis rotation)
    float sinp = 2.0f * (w * y - z * x);
    float pitch;
    if (std::abs(sinp) >= 1.0f) pitch = std::copysign(M_PI / 2.0f, sinp); // 防止数值误差
    else pitch = std::asin(sinp);
    // Yaw (z-axis rotation)
    float yaw = std::atan2(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z) );
    std::cout << std::fixed << std::setprecision(4)
          << "Roll : "  << roll  * 180.0f / M_PI << " deg, "
          << "Pitch: " << pitch * 180.0f / M_PI << " deg, "
          << "Yaw  : "   << yaw   * 180.0f / M_PI << " deg\n";


    std::cout.unsetf(std::ios::floatfield);
    std::cout << std::setprecision(6);

    // ===== hand =====
    std::cout << "hand_id: " << msg.hand_id << std::endl;
    std::cout << "hand_joint_num: " << msg.hand_joint_num << std::endl;

    if (msg.hand_joint_num > 0 && msg.hand_joint_num <= 60) {
        std::cout << std::fixed << std::setprecision(4);

        std::cout << "hand_qpos (" << msg.hand_joint_num << "):\n";
        for (int i = 0; i < msg.hand_joint_num; ++i) {
            std::cout << std::setw(10) << msg.hand_qpos[i] << " ";
        }
        std::cout << "\n";

        std::cout.unsetf(std::ios::floatfield);
        std::cout << std::setprecision(6);
    }

    std::cout << "timestamp: " << msg.timestamp << std::endl;
    std::cout << "=================================================\n";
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
        static auto sub = std::make_unique<
            custom::ChannelSubscriber<WR_GAE_Inference_Msg>>(
            cfg->inference_topic,
            &WR_GAE_Inference_Msg_desc,
            PrintInference
        );
        sub->InitChannel();
    }
    else if (choice == "2") {
        static auto sub = std::make_unique<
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

        static auto sub = std::make_unique<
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

        static auto sub = std::make_unique<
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

        static auto sub = std::make_unique<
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

        static auto sub = std::make_unique<
            custom::ChannelSubscriber<WR_GAE_ModelList_Msg>>(
            topic,
            &WR_GAE_ModelList_Msg_desc,
            PrintModelList
        );
        sub->InitChannel();
    }
    else if (choice == "7") {
        static auto sub = std::make_unique<
            custom::ChannelSubscriber<WR_GAE_FaultCode_Msg>>(
            cfg->fault_code_topic,
            &WR_GAE_FaultCode_Msg_desc,
            PrintFaultCode
        );
        sub->InitChannel();
    }
    else if (choice == "8") {
        static auto sub = std::make_unique<
            custom::ChannelSubscriber<WR_GAE_BodyPose_Msg>>(
            cfg->body_pose_topic,
            &WR_GAE_BodyPose_Msg_desc,
            PrintBodyPose
        );
        sub->InitChannel();
    }
    else if (choice == "9") {
        static auto sub = std::make_unique<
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
