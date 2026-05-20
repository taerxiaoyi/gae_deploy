#pragma once

#include "utility/tools.h"
#include "types/CustomTypes.h"
#include "utility/data_buffer.h"
#include "config/BaseRobotConfig.h"
#include "tasks/utils/mocap/MocapUEHeadGimbalData.h"
#include <custom/robot/channel/channel_subscriber.hpp>
namespace custom = alan::robot::channel;

class BaseHeadGimbalBackend {
public:
    BaseHeadGimbalBackend(std::shared_ptr<const BaseRobotConfig> cfg);
    virtual ~BaseHeadGimbalBackend() = default;
    virtual void sendGimbalCmd(const CustomTypes::HeadGimbalBackendRawCmd& raw_gimbal_cmd) = 0;

private:
    void MocapUEHeadGimbalCommandHandler(const MocapUEHeadGimbalData_MocapUEHeadGimbalMsg& msg);
    std::unique_ptr<custom::ChannelSubscriber<MocapUEHeadGimbalData_MocapUEHeadGimbalMsg>> head_gimbal_mocap_cmd_subscriber_; 

protected:
    std::shared_ptr<const BaseRobotConfig> cfg_;
    GimbalConfig head_gimbal_cfg;
    static constexpr float xianfei_maxLimits[3] = { 5000,   4000,   15500 };
    static constexpr float xianfei_minLimits[3] = { -5000, -13500, -15500 };
};
