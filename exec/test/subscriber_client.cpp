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
    std::cout << "warnlevel: " 
              << (msg.warnlevel ? msg.warnlevel : "null") << "\n";
    std::cout << "code     : " << msg.code << "\n";
    std::cout << "reserve  : " << static_cast<int>(msg.reserve) << "\n";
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
    std::cout << "1 -> WR/Inference\n";
    std::cout << "2 -> WR/LogGAE\n";
    std::cout << "3 -> WR/ModelSwitch / ModelSwitchResponse\n";
    std::cout << "4 -> WR/WebCmds / WebCmdsResponse\n";
    std::cout << "5 -> WR/SpecCmds / SpecCmdsResponse\n";
    std::cout << "6 -> WR/GetRobotModels / RobotModelsResponse\n";
    std::cout << "7 -> WR/FaultCode\n";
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
        std::cout << "  0 -> WR/ModelSwitch\n";
        std::cout << "  1 -> WR/ModelSwitchResponse\n";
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
        std::cout << "  0 -> WR/WebCmds\n";
        std::cout << "  1 -> WR/WebCmdsResponse\n";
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
        std::cout << "  0 -> WR/SpecCmds\n";
        std::cout << "  1 -> WR/SpecCmdsResponse\n";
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
        std::cout << "  0 -> WR/GetRobotModels\n";
        std::cout << "  1 -> WR/RobotModelsResponse\n";
        std::cout << "Input: ";

        int sub_choice = -1;
        std::cin >> sub_choice;

        std::string topic =
            (sub_choice == 0) ? "WR/GetRobotModels" :
            (sub_choice == 1) ? "WR/RobotModelsResponse" : "";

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
