#include <chrono>
#include <thread>
#include <iostream>
#include <iomanip>
#include "tasks/utils/mocap/MocapMsgSubscriber.h"
#include "config/BaseRobotConfig.h"
#include "utility/cxxopts.hpp"
#include "utility/tools.h"
#define LOG_USE_COLOR 1
#define LOG_USE_PREFIX 1
#include "utility/logger.h"

std::shared_ptr<BaseRobotConfig> cfg = nullptr;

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

    MocapMsgSubscriber subscriber(30.0f, 9, cfg);

    while (true) {
        MocapUEG1Data_MocapUEG1Msg msg = subscriber.subscribe();

        std::cout << "======= Mocap Frame Received =======" << std::endl;
        std::cout << "fps: ";
        std::cout << msg.fps << std::endl;

        std::cout << "timestamp: ";
        std::cout << msg.timestamp << std::endl;

        std::cout << "rot (12): [";
        for (int i = 0; i < 12; ++i) std::cout << msg.rot[i] << (i < 11 ? ", " : "]\n");

        std::cout << "xyz (45): [";
        for (int i = 0; i < 20; ++i) std::cout << msg.xyz[i] << (i < 19 ? ", " : "]\n");

        std::cout << "hands (23): [";
        for (int i = 0; i < 20; ++i) std::cout << msg.hands[i] << (i < 19 ? ", " : "]\n");
        
        dds_sleepfor(DDS_MSECS(50)); 
    }
}

