// sim2/real/head_gimbal_backend/xianfei/xianfei_head_gimbal_backend.cpp
#include "sim2/real/head_gimbal_backend/xianfei/xianfei_head_gimbal_backend.h"

XianfeiHeadGimbalBackend::XianfeiHeadGimbalBackend(std::shared_ptr<const BaseRobotConfig> cfg)
    : BaseHeadGimbalBackend(cfg)
{   
    ChannelFactory::Instance()->Init(cfg->domain_id); //, net_interface_.c_str()); // initialize DDS communication
    head_gimal_cmd_publisher_ = std::make_unique<ChannelPublisher<GimbalControl_>>(head_gimbal_cfg.head_gimbal_cmd_topic);
    head_gimal_cmd_publisher_->InitChannel();
}

void XianfeiHeadGimbalBackend::sendGimbalCmd(const CustomTypes::HeadGimbalBackendRawCmd& raw_gimbal_cmd) {
    GimbalControl_ msg {};
    for (int i = 0; i < 3; ++i){
        msg.op_value()[i] = tools::clip(raw_gimbal_cmd.RPY[i], xianfei_minLimits[i],xianfei_maxLimits[i]);
    }

    head_gimal_cmd_publisher_->Write(msg);
}
