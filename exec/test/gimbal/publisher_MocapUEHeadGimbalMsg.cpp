#include <chrono>
#include <thread>
#include <cmath>

#include "utility/tools.h"
#include "utility/cxxopts.hpp"
#include "config/BaseRobotConfig.h"
#include "tasks/utils/mocap/MocapUEHeadGimbalData.h"
#include "custom/robot/channel/channel_publisher.hpp"

namespace custom = alan::robot::channel;

std::shared_ptr<BaseRobotConfig> cfg = nullptr;

static float makeSinValue(float t, float lower, float upper, float freq_hz, float phase = 0.0f) {
    float center = 0.5f * (upper + lower);
    float amp    = 0.5f * (upper - lower);

    return center + amp * std::sin(2.0f * M_PI * freq_hz * t + phase);
}

int main(int argc, char** argv) {
    cxxopts::Options options("publisher_MocapUEHeadGimbalMsg", "publish simulated UE head gimbal cmd");
    tools::addCommonRobotOptions(options);
    options.add_options("program")
      ("topic", "dds topic : ue or web", cxxopts::value<std::string>()->default_value("ue"));

    auto result = options.parse(argc, argv);
    if(tools::handleCommonCliFlow(result, options)) return 0;
    if (!result.count("config")) {
        FRC_INFO("[Main] \n" << options.help());
        return 0;
    }

    std::string config_name = result["config"].as<std::string>();
    std::string topic       = result["topic"].as<std::string>();

    cfg = tools::loadConfig(config_name);

    std::string dds_topic;
    if (topic == "ue") {
        dds_topic = cfg->mocap_ue5_head_gimbal_topic;
    }
#ifdef USE_WEBCTRL
    else if (topic == "web") {
        dds_topic = cfg->mocap_ue5_web_topic;
    }
#endif
    else {
        FRC_ERROR("[Main] Invalid topic type: " << topic << "\n");
        return -1;
    }

    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id);

    custom::ChannelPublisher<MocapUEHeadGimbalData_MocapUEHeadGimbalMsg> pub(
        dds_topic,
        &MocapUEHeadGimbalData_MocapUEHeadGimbalMsg_desc
    );
    pub.InitChannel();

    // 0-滚转 roll, 1-俯仰 pitch, 2-航向 yaw
    const float op_upper_limits[3] = { 5000.0f,   4000.0f,  15500.0f};
    const float op_lower_limits[3] = {-5000.0f, -13500.0f, -15500.0f};

    MocapUEHeadGimbalData_MocapUEHeadGimbalMsg msg = {0};

    FRC_INFO("[Main] Starting dynamic head gimbal publisher...");
    FRC_INFO("[Main] Topic: " << dds_topic);

    int64_t frame = 0;
    auto start_time = std::chrono::steady_clock::now();

    while (true) {
        auto now = std::chrono::steady_clock::now();
        float t = std::chrono::duration<float>(now - start_time).count();

        // 动态生成三个轴的值
        msg.op_value[0] = makeSinValue(
            t,
            op_lower_limits[0],
            op_upper_limits[0],
            0.20f,
            0.0f
        );

        msg.op_value[1] = makeSinValue(
            t,
            op_lower_limits[1],
            op_upper_limits[1],
            0.15f,
            M_PI / 2.0f
        );

        msg.op_value[2] = makeSinValue(
            t,
            op_lower_limits[2],
            op_upper_limits[2],
            0.10f,
            M_PI
        );

        if (frame % 100 == 0) {
            FRC_INFO(
                "[Main] Sending " << topic
                << " frame " << frame
                << " | roll="  << msg.op_value[0]
                << " pitch=" << msg.op_value[1]
                << " yaw="   << msg.op_value[2]
            );
        }

        pub.Write(msg);
        frame++;

        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    return 0;
}
