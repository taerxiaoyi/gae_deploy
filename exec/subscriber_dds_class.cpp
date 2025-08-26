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
        MocapData msg = subscriber.subscribe();

        std::cout << "======= Mocap Frame Received =======" << std::endl;
       for (int i = 0; i < 21; ++i)
            std::cout << "[" << msg.teleop_obs[i][0] << ", "
                            << msg.teleop_obs[i][1] << ", "
                            << msg.teleop_obs[i][2] << "]"
                    << (i < 20 ? ", " : "]\n");

        for (int i = 0; i < 21; ++i)
            std::cout << "[" << msg.visualization[i][0] << ", "
                            << msg.visualization[i][1] << ", "
                            << msg.visualization[i][2] << "]"
                    << (i < 20 ? ", " : "]\n");

        std::this_thread::sleep_for(std::chrono::milliseconds(1000)); // 每秒采样一次
    }
    
    // while (true) {
    //     auto hands_data = subscriber.subscribeHands();

    //     std::cout << "======= Mocap Hands Frame Received =======" << std::endl;

    //     // 1. 打印 hands_joints (2x7) 展平
    //     const auto& hands_flat = hands_data.at("hands_joints");
    //     std::cout << "hands_joints (2x7):" << std::endl;
    //     for (int i = 0; i < 2; ++i) {
    //         std::cout << "  Hand " << i << ": [ ";
    //         for (int j = 0; j < 7; ++j) {
    //             std::cout << std::fixed << std::setprecision(3) << hands_flat[i * 7 + j] << " ";
    //         }
    //         std::cout << "]" << std::endl;
    //     }

    //     // 2. 打印 left_wrist_joints
    //     const auto& left = hands_data.at("left_wrist_joints");
    //     std::cout << "left_wrist_joints: [ ";
    //     for (int i = 0; i < left.size(); ++i) {
    //         std::cout << std::fixed << std::setprecision(3) << left[i] << " ";
    //     }
    //     std::cout << "]" << std::endl;

    //     // 3. 打印 right_wrist_joints
    //     const auto& right = hands_data.at("right_wrist_joints");
    //     std::cout << "right_wrist_joints: [ ";
    //     for (int i = 0; i < right.size(); ++i) {
    //         std::cout << std::fixed << std::setprecision(3) << right[i] << " ";
    //     }
    //     std::cout << "]" << std::endl;

    //     std::this_thread::sleep_for(std::chrono::milliseconds(1000)); // 每秒打印一次
    // }
    

}

