#include "tasks/utils/mocap/MocapMsgSubscriber.h"

MocapMsgSubscriber::MocapMsgSubscriber(float fps, int length, std::shared_ptr<const BaseRobotConfig> cfg)
    : fps_(fps), length_(length), cfg_(cfg)
{   
    participant_ = dds_create_participant(cfg->mocap_domain_id, nullptr, nullptr); 
    if (participant_ < 0) {
        FRC_ERROR("[MocapMsgSubscriber.Const] predefine:failed_create_dds_participant");
        throw std::runtime_error("[MocapMsgSubscriber.Const] Failed to create DDS participant");
    }

    topic_ = dds_create_topic(participant_, &WR_GAE_MocapUE_Msg_desc, cfg->mocap_ue5_topic.c_str(), nullptr, nullptr);
    if (topic_ < 0) {
        FRC_ERROR("[MocapMsgSubscriber.Const] predefine:failed_create_dds_topic");
        throw std::runtime_error("[MocapMsgSubscriber.Const] Failed to create DDS topic");
    }

    // create QoS for Reader 
    dds_qos_t* reader_qos = dds_create_qos();
    dds_qset_history(reader_qos, DDS_HISTORY_KEEP_LAST, MAX_SAMPLES);
    dds_qset_resource_limits(reader_qos, MAX_SAMPLES, DDS_LENGTH_UNLIMITED, DDS_LENGTH_UNLIMITED);

    // create reader
    reader_ = dds_create_reader(participant_, topic_, reader_qos, nullptr);
    dds_delete_qos(reader_qos); 
    if (reader_ < 0) {
        FRC_ERROR("[MocapMsgSubscriber.Const] predefine:failed_create_dds_reader");
        throw std::runtime_error("[MocapMsgSubscriber.Const] Failed to create DDS reader");
    }

    FRC_INFO("[MocapMsgSubscriber.Const] predefine:waiting_mocap_publisher");
    dds_set_status_mask(reader_, DDS_SUBSCRIPTION_MATCHED_STATUS | DDS_DATA_AVAILABLE_STATUS);

    bool matched = false;
    WR_GAE_MocapUE_Msg samples[MAX_SAMPLES];
    void* samples_void[MAX_SAMPLES];
    dds_sample_info_t infos[MAX_SAMPLES];

    while (true) {
        uint32_t status = 0;
        dds_get_status_changes(reader_, &status);
        if (!matched && (status & DDS_SUBSCRIPTION_MATCHED_STATUS)) {
            FRC_HIGHLIGHT("[MocapMsgSubscriber.Const] predefine:found_mocap_publisher");
            FRC_INFO("[MocapMsgSubscriber.Const] predefine:waiting_first_mocap_data");
            matched = true;
        }
        if (matched) {
            for (int i = 0; i < MAX_SAMPLES; ++i) samples_void[i] = &samples[i];
            int ret = dds_read(reader_, samples_void, infos, MAX_SAMPLES, MAX_SAMPLES);
            if (ret > 0 && infos[ret - 1].valid_data) {
                FRC_HIGHLIGHT("[MocapMsgSubscriber.Const] predefine:first_mocap_data_received");
                last_msg_  = samples[ret - 1];
                has_msg_   = true;
                msg_fps_   = last_msg_.fps;
                msg_hands_ = last_msg_.fingers[0];
                DBG_INFO("[MocapMsgSubscriber.Const] fps: " << msg_fps_ << ", use hand: " << msg_hands_);
                break;
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
 
    DBG_INFO("[MocapMsgSubscriber.Const] Initialization Done!");
}

WR_GAE_MocapUE_Msg MocapMsgSubscriber::subscribe() {
    WR_GAE_MocapUE_Msg samples[MAX_SAMPLES];
    void* samples_void[MAX_SAMPLES];
    dds_sample_info_t infos[MAX_SAMPLES];

    for (int i = 0; i < MAX_SAMPLES; ++i) samples_void[i] = &samples[i];
    int ret = dds_read(reader_, samples_void, infos, MAX_SAMPLES, MAX_SAMPLES);
    
// #ifdef USE_ENCRYPTION
//     if (!HaspWatcher::instance().isLicenseValid()) {
//         // TODO
//         FRC_ERROR("加密狗丢失：暂停业务逻辑...");
//     } 
// #endif 

    if (ret > 0 && infos[ret - 1].valid_data
// #ifdef USE_ENCRYPTION
//          && HaspWatcher::instance().isLicenseValid()
// #endif       
        ) {
        last_msg_ = samples[ret - 1];
        has_msg_ = true;
        msg_hands_ = last_msg_.fingers[0];
        return last_msg_;
    }

    if (has_msg_) {
        FRC_WARN("[MocapMsgSubscriber.subscribe] predefine:no_new_mocap_message");
        return last_msg_;
    }

    FRC_CRITICAL("[MocapMsgSubscriber.subscribe] No mocap data available, exiting!");
    std::exit(EXIT_FAILURE);
}

MocapMsgSubscriber::~MocapMsgSubscriber() {
    if (reader_ > 0) dds_delete(reader_);
    if (topic_ > 0) dds_delete(topic_);
    if (participant_ > 0) dds_delete(participant_);
}

