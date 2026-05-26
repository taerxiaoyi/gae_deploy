#include "client/model_heart.h"

ModelHeart::ModelHeart(std::shared_ptr<const BaseRobotConfig> cfg)
    : fps(cfg->model_heart_pub_hz)
{
    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id);
    model_heart_publisher_ = std::make_unique<custom::ChannelPublisher<WR_GAE_ModelHeart_Msg>>(cfg->model_heart_topic, &WR_GAE_ModelHeart_Msg_desc);
    model_heart_publisher_->InitChannel();

    pub_thread_ = std::thread(&ModelHeart::publisherLoop, this);
    FRC_INFO("[ModelHeart] ModelHeart publisher started.");
    pub_thread_.detach();
}

ModelHeart::~ModelHeart() {
    // 停止发布器（可选，防止多线程写入）
    if (model_heart_publisher_) {
        model_heart_publisher_.reset();
    }
    if (pub_thread_.joinable()) {
        pub_thread_.join(); 
    }
}

void ModelHeart::publisherLoop() {
    const auto frame_duration = std::chrono::milliseconds(static_cast<int>(1000.0 / fps));
    while (true) {   // 你自己的运行标志
        auto start = std::chrono::steady_clock::now();

        WR_GAE_ModelHeart_Msg msg;
        msg.heart = WR_GAE_ModelHeart_RUN;

        // 填充消息内容
        msg.timestamp = static_cast<int32_t>(
            std::chrono::duration_cast<std::chrono::seconds>(
                std::chrono::system_clock::now().time_since_epoch()
            ).count()
        );

        // 发布消息
        if (model_heart_publisher_) {
            model_heart_publisher_->Write(msg);
        }

        // 控制消息发布频率
        auto end = std::chrono::steady_clock::now();
        auto elapsed = end - start;

        if (elapsed < frame_duration) {
            std::this_thread::sleep_for(frame_duration - elapsed);
        }
    }
}