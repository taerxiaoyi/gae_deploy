#include <chrono>
#include <thread>
#include "utility/tools.h"
#include "utility/cxxopts.hpp"
#include "config/BaseRobotConfig.h"
#include "tasks/utils/mocap/MocapUEHeadGimbalData.h"
#include "custom/robot/channel/channel_publisher.hpp"
namespace custom = alan::robot::channel;

std::shared_ptr<BaseRobotConfig> config = nullptr;

static float makeSinValue(float t, float lower, float upper, float freq_hz, float phase = 0.0f) {
    float center = 0.5f * (upper + lower);
    float amp    = 0.5f * (upper - lower);

    return center + amp * std::sin(2.0f * M_PI * freq_hz * t + phase);
}

int main(int argc, char** argv) {
    ProgramOptions opts;
    std::string exec_name = tools::getExecFileName(argv);
    cxxopts::Options options(exec_name, "publish gimbal cmd");
    tools::addCommonRobotOptions(options);
    
    auto result = options.parse(argc, argv);
    if(tools::handleCommonCliFlow(result, options)) return 0;
    if(!tools::getCommonOpts(opts, result)) return -1;
    
    config = tools::loadConfig(opts.config_name);
    tools::adjustConfigByOpts(config, opts);

    auto head_gimbal_config = config->getHeadGimbalConfig(config->head_gimbal_type);

    custom::ChannelFactory::Instance()->Init(config->domain_id);
    custom::ChannelPublisher<MocapUEHeadGimbalData_Msg> pub(head_gimbal_config.head_gimbal_cmd_topic, &MocapUEHeadGimbalData_Msg_desc);
    pub.InitChannel();

    // 0-滚转 roll, 1-俯仰 pitch, 2-航向 yaw
    const float op_upper_limits[3] = { 5000.0f,   4000.0f,  15500.0f};
    const float op_lower_limits[3] = {-5000.0f, -13500.0f, -15500.0f};

    // construct msg
    MocapUEHeadGimbalData_Msg msg = {0};

    FRC_INFO("[Main] Starting dynamic head gimbal Control publisher...");
    FRC_INFO("[Main] Topic: " << head_gimbal_config.head_gimbal_cmd_topic);

    int64_t frame = 0;
    auto start_time = std::chrono::steady_clock::now();

    while (true)
    {   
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
                "[Main] Sending " << head_gimbal_config.head_gimbal_cmd_topic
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
