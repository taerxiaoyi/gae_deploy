#include "tasks/utils/mocap/MocapMsgSubscriber.h"

MocapMsgSubscriber::MocapMsgSubscriber(float fps, int length, std::shared_ptr<const BaseRobotConfig> cfg)
    : fps_(fps), length_(length), cfg_(cfg)
{
    participant_ = dds_create_participant(cfg_->mocap_domain_id, nullptr, nullptr);
    if (participant_ < 0) {
        FRC_ERROR("[MocapMsgSubscriber.Const] predefine:failed_create_dds_participant");
        throw std::runtime_error("[MocapMsgSubscriber.Const] Failed to create DDS participant");
    }

    topic_ = dds_create_topic(participant_, &WR_GAE_MocapUE_Msg_desc, cfg->mocap_ue5_topic.c_str(), nullptr, nullptr);
    if (topic_ < 0) {
        FRC_ERROR("[MocapMsgSubscriber.Const] predefine:failed_create_dds_topic");
        throw std::runtime_error("[MocapMsgSubscriber.Const] Failed to create DDS topic");
    }

    // ---------------- Reader QoS（low latency） ----------------
    dds_qos_t* qos = dds_create_qos();
    dds_qset_reliability(qos, DDS_RELIABILITY_BEST_EFFORT, 0);
    dds_qset_history(qos, DDS_HISTORY_KEEP_LAST, 1);
    dds_qset_resource_limits(qos, 1, 1, 1);

    // ---------------- Listener ----------------
    dds_listener_t* listener = dds_create_listener(this);
    dds_lset_data_available(listener, &MocapMsgSubscriber::onDataAvailable);

    reader_ = dds_create_reader(participant_, topic_, qos, listener);

    dds_delete_qos(qos);
    dds_delete_listener(listener);

    if (reader_ < 0) {
        FRC_ERROR("[MocapMsgSubscriber.Const] predefine:failed_create_dds_reader");
        throw std::runtime_error("[MocapMsgSubscriber.Const] Failed to create DDS reader");
    }

    FRC_INFO("[MocapMsgSubscriber.Const] predefine:waiting_mocap_publisher");
    {
#if USE_WEBCTRL
        sleep(1);
        if (first_msg_received_ == false) FRC_ERROR("[MocapMsgSubscriber.Const] predefine:failed_find_mocap_data");
#endif
        std::unique_lock<std::mutex> lk(init_mutex_);
        init_cv_.wait(lk, [&]() { return first_msg_received_; });
    }
}

void MocapMsgSubscriber::onDataAvailable(dds_entity_t reader, void* arg)
{
    auto* self = static_cast<MocapMsgSubscriber*>(arg);

    WR_GAE_MocapUE_Msg sample;
    void* samples[1] = { &sample };
    dds_sample_info_t info;

    int ret = dds_take(reader, samples, &info, 1, 1);
    if (ret > 0 && info.valid_data) {
        self->last_msg_ = sample;
        self->has_msg_.store(true, std::memory_order_release);

        if (!self->first_msg_received_) {
            std::lock_guard<std::mutex> lk(self->init_mutex_);
            self->first_msg_received_ = true;
            self->init_cv_.notify_all();
            FRC_HIGHLIGHT("[MocapMsgSubscriber.Const] predefine:first_mocap_data_received");
        }
    }
}

WR_GAE_MocapUE_Msg MocapMsgSubscriber::subscribe() const
{
    if(ready()){
        return last_msg_;
    } else {
        FRC_CRITICAL("[MocapMsgSubscriber.subscribe] predefine:no_mocap_data_available");
        std::exit(EXIT_FAILURE);
    }
}

MocapMsgSubscriber::~MocapMsgSubscriber()
{
    if (reader_ > 0) dds_delete(reader_);
    if (topic_ > 0) dds_delete(topic_);
    if (participant_ > 0) dds_delete(participant_);
}

