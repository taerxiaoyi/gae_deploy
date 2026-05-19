#include "client/log_GAE.h"

LogGAE::LogGAE(std::shared_ptr<const BaseRobotConfig> cfg)
{
    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id);
    log_GAE_publisher_ = std::make_unique<custom::ChannelPublisher<WR_GAE_LogGAE_Msg>>(cfg->log_gae_topic, &WR_GAE_LogGAE_Msg_desc);
    log_GAE_publisher_->InitChannel();
}

LogGAE::~LogGAE() {
    // 停止发布器（可选，防止多线程写入）
    if (log_GAE_publisher_) {
        log_GAE_publisher_.reset();
    }
}

void LogGAE::publisher(const std::string& log_info, const int16_t level) {

    std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_pub_time).count();

    // 如果两次发送间隔不足 30ms，等待
    if (elapsed < 30) {
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
    }
    last_pub_time = std::chrono::steady_clock::now();

    WR_GAE_LogGAE_Msg msg;
    // 填充消息内容
    msg.level = level;  // 示例日志级别
    msg.log_info = const_cast<char*>(log_info.c_str());
    msg.timestamp = static_cast<int32_t>(
        std::chrono::duration_cast<std::chrono::seconds>(
            std::chrono::system_clock::now().time_since_epoch()
        ).count()
    );

    // 发布消息
    if (log_GAE_publisher_) {
        log_GAE_publisher_->Write(msg);
    }

}