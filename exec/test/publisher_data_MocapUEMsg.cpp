#include <chrono>
#include <thread>
#include <fstream>
#include <vector>
#include <iostream>
#include <string>

#include "config/BaseRobotConfig.h"
#include "utility/tools.h"
#include "utility/logger.h"
#include "utility/cxxopts.hpp"
#include "tasks/utils/mocap/MocapUEMsg.h"
#include "custom/robot/channel/channel_publisher.hpp"
#include <utility/rapidjson/reader.h>
#include <utility/rapidjson/istreamwrapper.h>
using namespace rapidjson;

namespace custom = alan::robot::channel;

std::shared_ptr<BaseRobotConfig> cfg = nullptr;
int frame_idx = 0;

std::string SelectTopicNameFromKeyboard(std::shared_ptr<BaseRobotConfig> cfg_) {
    int choice = 0;
    std::cout << "Select channel type:\n"
              << "1 -> cfg->mocap_ue5_topic\n"
              << "2 -> local\n"
#if USE_WEBCTRL
              << "3 -> cfg->mocap_ue5_web_topic\n"
#endif
              << "Enter choice: ";
    std::cin >> choice;

    switch (choice) {
        case 1: return cfg->mocap_ue5_topic;
        case 2: return "local";
#if USE_WEBCTRL
        case 3: return cfg->mocap_ue5_web_topic;
#endif
        default:
            std::cerr << "Invalid choice, defaulting to cfg->mocap_ue5_topic\n";
            return cfg->mocap_ue5_topic;
    }
}

struct MocapSaxHandler : public BaseReaderHandler<UTF8<>, MocapSaxHandler> {
    custom::ChannelPublisher<MocapUE_Msg>* pub = nullptr;

    // 当前解析状态
    std::string current_key;
    MocapUE_Msg current_msg{};
    std::vector<float> xyz, wxyz, fingers;
    int timestamp = 0;
    bool in_frames_array = false;
    bool in_frame_obj = false;
    std::chrono::time_point<std::chrono::steady_clock> next_time = std::chrono::steady_clock::now();

    MocapSaxHandler(custom::ChannelPublisher<MocapUE_Msg>* p) : pub(p) {}

    bool Key(const char* str, SizeType len, bool) {
        current_key.assign(str, len);
        return true;
    }

    bool StartArray() {
        if (current_key == "frames") in_frames_array = true;
        else if (current_key == "xyz") xyz.clear();
        else if (current_key == "wxyz") wxyz.clear();
        else if (current_key == "fingers") fingers.clear();
        return true;
    }

    bool EndArray(SizeType) {
        return true;
    }

    bool StartObject() {
        if (in_frames_array) {
            in_frame_obj = true;
            current_msg = MocapUE_Msg{};
            xyz.clear(); wxyz.clear(); fingers.clear();
        }
        return true;
    }

    bool EndObject(SizeType) {
        if (in_frame_obj) {
            current_msg.timestamp = ++timestamp;
            memcpy(current_msg.xyz, xyz.data(), xyz.size() * sizeof(float));
            memcpy(current_msg.wxyz, wxyz.data(), wxyz.size() * sizeof(float));
            memcpy(current_msg.fingers, fingers.data(), fingers.size() * sizeof(float));

            next_time += std::chrono::milliseconds(10);
            std::this_thread::sleep_until(next_time);

            FRC_INFO("[SAX] Sending MocapUE frame " << current_msg.timestamp);
            pub->Write(current_msg);
            in_frame_obj = false;
            frame_idx += 1;
        }
        return true;
    }

    bool Double(double d) {
        if (current_key == "fps") current_msg.fps = static_cast<float>(d);
        else if (current_key == "xyz") xyz.push_back(static_cast<float>(d));
        else if (current_key == "wxyz") wxyz.push_back(static_cast<float>(d));
        else if (current_key == "fingers") fingers.push_back(static_cast<float>(d));
        return true;
    }

    bool Int(int i) {
        if (current_key == "fps") current_msg.fps = static_cast<float>(i);
        return true;
    }
};


int main(int argc, char** argv) {
    cxxopts::Options options("publisher_dds", "publish simulated UE pose");
    tools::addCommonRobotOptions(options);

    auto result = options.parse(argc, argv);
    if(tools::handleCommonCliFlow(result, options)) return 0;
    if (!result.count("config")) {
        FRC_INFO("[Main]\n" << options.help());
        return 0;
    }

    std::string config_name = result["config"].as<std::string>();
    cfg = tools::loadConfig(config_name);

    FRC_INFO("[Main] Starting...");
    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id);
    std::string topic_name = SelectTopicNameFromKeyboard(cfg);
    custom::ChannelPublisher<MocapUE_Msg> pub(topic_name.c_str(), &MocapUE_Msg_desc);
    pub.InitChannel();

    std::ifstream ifs(getPath("resources/data/mocap_record.json"));
    IStreamWrapper isw(ifs);
    Reader reader;
    MocapSaxHandler handler(&pub);

    using clock = std::chrono::steady_clock;
    auto loop_start = clock::now();

    if (!reader.Parse(isw, handler)) {
        std::cerr << "SAX parse error\n";
        return -1;
    }

    auto exec_us = std::chrono::duration_cast<std::chrono::microseconds>(clock::now() - loop_start).count();
    FRC_INFO("[Main] Loop exec time = " << exec_us << " us; " << "frame_idx = " << frame_idx);

    return 0;
}
