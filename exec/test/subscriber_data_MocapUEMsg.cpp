#include <chrono>
#include <thread>
#include <iomanip>
#include <fstream>
#include <vector>
#include <csignal> 

#include "utility/json.hpp"
#include "tasks/utils/mocap/MocapMsgSubscriber.h"
#include "config/BaseRobotConfig.h"
#include "utility/cxxopts.hpp"
#include "utility/tools.h"
#include "utility/logger.h"

using json = nlohmann::json;

std::shared_ptr<BaseRobotConfig> cfg = nullptr;

volatile std::sig_atomic_t stop_flag = 0;

void handleSigint(int sig) { stop_flag = 1;}

int main(int argc, char** argv) {
    std::signal(SIGINT, handleSigint);

    cxxopts::Options options("subscriber_class", "Subscribe Mocap Data");
    tools::addCommonRobotOptions(options);

    auto result = options.parse(argc, argv);
    if(tools::handleCommonCliFlow(result, options)) return 0;
    if (!result.count("config")) {
        FRC_INFO("[Main]\n" << options.help());
        return 0;
    }

    GlobalSettings::setLanguage(
        GlobalSettings::parseLanguage(result["lang"].as<std::string>())
    );

    std::string config_name = result["config"].as<std::string>();
    cfg = tools::loadConfig(config_name);

    // MocapMsgSubscriber subscriber(30.0f, 9, cfg);

    // 用线程初始化 subscriber（防止阻塞主线程）
    std::unique_ptr<MocapMsgSubscriber> subscriber = nullptr;
    std::thread init_thread([&]() {
        subscriber = std::make_unique<MocapMsgSubscriber>(cfg);
    });

    while (!subscriber && !stop_flag) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    if (stop_flag) {
        FRC_INFO("[Init] Interrupted during subscriber init");
        // if (init_thread.joinable()) init_thread.join();

        // std::exit(0);
        return 0;
    }
    if (init_thread.joinable()) init_thread.join();

    json root;
    root["frames"] = json::array();

    int frame_count = 0;

    using clock = std::chrono::steady_clock;
    auto loop_start = clock::now();
    auto next_time = clock::now();

    while (true) {
        if (stop_flag) {
            FRC_INFO("[Recorder] Ctrl+C detected, stopping...");
            break;
        }

        MocapUE_Msg msg = subscriber->subscribeMsg();

        json frame;
        frame["fps"] = msg.fps;

        // xyz
        frame["xyz"] = json::array();
        for (int i = 0; i < 45; ++i) {
            frame["xyz"].push_back(msg.xyz[i]);
        }

        // wxyz
        frame["wxyz"] = json::array();
        for (int i = 0; i < 60; ++i) {
            frame["wxyz"].push_back(msg.wxyz[i]);
        }

        // fingers
        frame["fingers"] = json::array();
        for (int i = 0; i < 15; ++i) {
            frame["fingers"].push_back(msg.fingers[i]);
        }

        root["frames"].push_back(frame);

        frame_count++;
        FRC_INFO("[Recorder] Recorded frame " << frame_count);

        // 控制 100Hz
        next_time += std::chrono::milliseconds(10);
        std::this_thread::sleep_until(next_time);
    }

    auto exec_us = std::chrono::duration_cast<std::chrono::microseconds>(
        clock::now() - loop_start
    ).count();

    FRC_INFO("[Main] Loop exec time = " << exec_us 
             << " us; frame_count = " << frame_count);

    std::ofstream ofs("mocap_record_01.json");
    ofs << std::setw(2) << root;
    ofs.close();

    FRC_INFO("[Recorder] Data saved to mocap_record_01.json");

    if (init_thread.joinable()) init_thread.join();

    return 0;
}