#include "client/status_GAE.h"

GAERobotStatus::GAERobotStatus(std::shared_ptr<const BaseRobotConfig> cfg, WR_GAE_GAERobotStatus_Msg& status_msg)
    : fps(cfg->GAE_status_pub_hz),
          status_msg_(status_msg)
{
    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id);
    pub_ = std::make_unique<custom::ChannelPublisher<WR_GAE_GAERobotStatus_Msg>>(cfg->GAE_status_topic, &WR_GAE_GAERobotStatus_Msg_desc);
    pub_->InitChannel();

    pub_thread_ = std::thread(&GAERobotStatus::publisherLoop, this);
    FRC_INFO("[GAERobotStatus] GAERobotStatus publisher started.");
}

GAERobotStatus::~GAERobotStatus() {
    is_run_ = false;
    if (pub_thread_.joinable()) pub_thread_.join(); 
}

void GAERobotStatus::publisherLoop() {
    const auto frame_duration = std::chrono::milliseconds(static_cast<int>(1000.0 / fps));
    while (is_run_) {   // 你自己的运行标志
        auto start = std::chrono::steady_clock::now();
        WR_GAE_GAERobotStatus_Msg msg = status_msg_;
        // 发布消息
        if (pub_) pub_->Write(msg);
        // 控制消息发布频率
        auto end = std::chrono::steady_clock::now();
        auto elapsed = end - start;

        if (elapsed < frame_duration) std::this_thread::sleep_for(frame_duration - elapsed);
    }
}