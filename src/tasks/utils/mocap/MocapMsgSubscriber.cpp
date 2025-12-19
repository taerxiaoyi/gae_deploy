#include "tasks/utils/mocap/MocapMsgSubscriber.h"

MocapMsgSubscriber::MocapMsgSubscriber(float fps, int length, std::shared_ptr<const BaseRobotConfig> cfg)
    : fps_(fps), length_(length), cfg_(cfg)
{
    participant_ = dds_create_participant(cfg->mocap_domain_id, nullptr, nullptr); 
    if (participant_ < 0) {
        FRC_ERROR("[MocapMsgSubscriber.Const] Failed to create DDS participant.");
        throw std::runtime_error("[MocapMsgSubscriber.Const] Failed to create DDS participant");
    }

    topic_ = dds_create_topic(participant_, &WR_GAE_MocapUEMsg_desc, cfg->mocap_ue5_topic.c_str(), nullptr, nullptr);
    if (topic_ < 0) {
        FRC_ERROR("[MocapMsgSubscriber.Const] Failed to create DDS topic.");
        throw std::runtime_error("[MocapMsgSubscriber.Const] Failed to create DDS topic");
    }

    // 创建 Reader 的 QoS
    dds_qos_t* reader_qos = dds_create_qos();
    dds_qset_history(reader_qos, DDS_HISTORY_KEEP_LAST, MAX_SAMPLES);
    dds_qset_resource_limits(reader_qos, MAX_SAMPLES, DDS_LENGTH_UNLIMITED, DDS_LENGTH_UNLIMITED);

    // 直接用 participant 创建 reader，并传 QoS
    reader_ = dds_create_reader(participant_, topic_, reader_qos, nullptr);
    dds_delete_qos(reader_qos); 
    if (reader_ < 0) {
        FRC_ERROR("[MocapMsgSubscriber.Const] Failed to create DDS reader.");
        throw std::runtime_error("[MocapMsgSubscriber.Const] Failed to create DDS reader");
    }

    FRC_INFO("[MocapMsgSubscriber.Const] predefine:waiting_mocap_publisher");
    dds_set_status_mask(reader_, DDS_SUBSCRIPTION_MATCHED_STATUS | DDS_DATA_AVAILABLE_STATUS);

    bool matched = false;
    WR_GAE_MocapUEMsg samples[MAX_SAMPLES];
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
                break;
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    msg_fps_ = 0;
    msg_hands_ = 0;
    has_msg_ = false;
 
    DBG_INFO("[MocapMsgSubscriber.Const] Initialization Done!");
}

WR_GAE_MocapUEMsg MocapMsgSubscriber::subscribe() {
    WR_GAE_MocapUEMsg samples[MAX_SAMPLES];
    void* samples_void[MAX_SAMPLES];
    dds_sample_info_t infos[MAX_SAMPLES];

    for (int i = 0; i < MAX_SAMPLES; ++i) samples_void[i] = &samples[i];
    int ret = dds_read(reader_, samples_void, infos, MAX_SAMPLES, MAX_SAMPLES);
    
// #ifdef USE_ENCRYPTION
//     if (!HaspWatcher::instance().isLicenseValid()) {
//         FRC_ERROR("⏸ 加密狗丢失：暂停业务逻辑...");
//     } 
// #endif 

    if (ret > 0 && infos[ret - 1].valid_data
// #ifdef USE_ENCRYPTION
//          && HaspWatcher::instance().isLicenseValid()
// #endif       
        ) {
        last_msg_ = samples[ret - 1];
        has_msg_ = true;
        return last_msg_;
    }

    if (has_msg_) {
        FRC_WARN("[MocapMsgSubscriber.subscribe] No new message, use last message");
        return last_msg_;
    }

    // 从未收到过数据 → 直接退出
    FRC_CRITICAL("[MocapMsgSubscriber.subscribe] No mocap data available, exiting!");
    std::exit(EXIT_FAILURE);
}


std::unordered_map<std::string, Eigen::VectorXf> MocapMsgSubscriber::subscribeHands() {
    // 提前定义并初始化返回值
    std::unordered_map<std::string, Eigen::VectorXf> result;
    result["hands_joints"]       = Eigen::VectorXf::Zero(14);
    result["left_wrist_joints"]  = Eigen::VectorXf::Zero(3);
    result["right_wrist_joints"] = Eigen::VectorXf::Zero(3);
    result["valid"]              = Eigen::VectorXf::Zero(1);  // 0 表示无效

    if (!msg_hands_) {
        return result;  // 直接返回空数据 + valid = 0
    }

    // 尝试读取数据
    MocapMsg samples[1];
    void* samples_void[1] = { &samples[0] };
    dds_sample_info_t infos[1];

    int ret = dds_read(reader_, samples_void, infos, 1, 1);
    if (ret <= 0 || !infos[0].valid_data) {
        return result;  // 无效数据，也返回 default 向量 + valid = 0
    }

    const auto& sample = samples[0];

    // 读取有效数据
    std::memcpy(result["hands_joints"].data(), sample.hands_joints, sizeof(float) * 14);
    std::memcpy(result["left_wrist_joints"].data(), sample.left_wrist_joints, sizeof(float) * 3);
    std::memcpy(result["right_wrist_joints"].data(), sample.right_wrist_joints, sizeof(float) * 3);
    result["valid"] = Eigen::VectorXf::Constant(1, 1.0f);

    return result;
}


MocapMsgSubscriber::~MocapMsgSubscriber() {
    if (reader_ > 0) dds_delete(reader_);
    if (topic_ > 0) dds_delete(topic_);
    if (participant_ > 0) dds_delete(participant_);
}

