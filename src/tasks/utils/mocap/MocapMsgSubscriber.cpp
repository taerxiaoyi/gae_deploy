#include "tasks/utils/mocap/MocapMsgSubscriber.h"

MocapMsgSubscriber::MocapMsgSubscriber(float fps, int length, std::shared_ptr<const BaseRobotConfig> cfg)
    : fps_(fps), length_(length), cfg_(cfg)
{
    participant_ = dds_create_participant(cfg->mocap_domain_id, nullptr, nullptr); 
    if (participant_ < 0) {
        FRC_ERROR("[MocapMsgSubscriber.Const] Failed to create DDS participant.");
        throw std::runtime_error("[MocapMsgSubscriber.Const] Failed to create DDS participant");
    }

    topic_ = dds_create_topic(participant_, &MocapUEG1Data_MocapUEG1Msg_desc, cfg->mocap_ue5_topic.c_str(), nullptr, nullptr);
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

    FRC_INFO("[MocapMsgSubscriber.Const] Waiting for Publisher....");
    dds_set_status_mask(reader_, DDS_SUBSCRIPTION_MATCHED_STATUS);

    while (true) {
        uint32_t status = 0;
        dds_get_status_changes(reader_, &status);
        if (status & DDS_SUBSCRIPTION_MATCHED_STATUS) {
            FRC_INFO("[MocapMsgSubscriber.Const] discover publisher!");
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    msg_fps_ = 0;
    msg_hands_ = 0;
    has_msg_ = false;
 
    FRC_INFO("[MocapMsgSubscriber.Const] Initialization Done!");
}

// MocapUEG1Data_MocapUEG1Msg MocapMsgSubscriber::subscribe() {
//     MocapUEG1Data_MocapUEG1Msg result;

//     // get MAX_SAMPLES messages
//     MocapUEG1Data_MocapUEG1Msg samples[MAX_SAMPLES];
//     void* samples_void[MAX_SAMPLES];
//     dds_sample_info_t infos[MAX_SAMPLES];

//     for (int i = 0; i < MAX_SAMPLES; ++i) samples_void[i] = &samples[i];

//     int ret = dds_read(reader_, samples_void, infos, MAX_SAMPLES, MAX_SAMPLES);
//     if (ret <= 0) {
//         FRC_INFO("[MocapMsgSubscriber.subscribe] no new messages");
//         return result;
//     }

//     result = samples[ret - 1];

//     return result;
// }

MocapUEG1Data_MocapUEG1Msg MocapMsgSubscriber::subscribe() {
    MocapUEG1Data_MocapUEG1Msg samples[MAX_SAMPLES];
    void* samples_void[MAX_SAMPLES];
    dds_sample_info_t infos[MAX_SAMPLES];

    for (int i = 0; i < MAX_SAMPLES; ++i) samples_void[i] = &samples[i];

    int ret = dds_read(reader_, samples_void, infos, MAX_SAMPLES, MAX_SAMPLES);

    if (ret > 0 && infos[ret - 1].valid_data) {
        last_msg_ = samples[ret - 1];
        has_msg_ = true;
        return last_msg_;
    }

    if (has_msg_) {
        // 没新数据，返回上一次值
        FRC_WARN("[MocapMsgSubscriber.subscribe] No new message, using last value");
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

