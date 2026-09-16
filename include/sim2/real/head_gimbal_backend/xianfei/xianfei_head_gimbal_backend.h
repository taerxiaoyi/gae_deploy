#pragma once

#include "utility/real/wlrobot_tools.h"
#include "utility/real/gimbal/xianfei_tools.h"
#include "sim2/real/head_gimbal_backend/head_gimbal_backend_registry.h"

class XianfeiHeadGimbalBackend : public BaseHeadGimbalBackend {
public:
    XianfeiHeadGimbalBackend(std::shared_ptr<const BaseRobotConfig> cfg);
    void sendGimbalCmd(const CustomTypes::HeadGimbalBackendRawCmd& raw_gimbal_cmd) override;

private:
    std::unique_ptr<ChannelPublisher<GimbalControl_>> head_gimal_cmd_publisher_;             // publisher
};

static bool registered_xianfei_head_gimbal_backend = [](){
    HeadGimbalBackendRegistry::instance().registerHeadGimbalBackend(
        "xianfei",
        [](auto cfg){
            return std::make_unique<XianfeiHeadGimbalBackend>(cfg);
        }
    );
    return true;
}();



