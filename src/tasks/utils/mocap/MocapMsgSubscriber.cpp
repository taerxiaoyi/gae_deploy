#include "tasks/utils/mocap/MocapMsgSubscriber.h"

dds_entity_t MocapMsgSubscriber::createParticipant(int domain_id, const std::string& error_msg) {
    dds_entity_t participant = dds_create_participant(domain_id, nullptr, nullptr);
    if (participant < 0) {
        FRC_ERROR("[MocapMsgSubscriber.createParticipant] " << error_msg);
        throw std::runtime_error("[MocapMsgSubscriber.createParticipant] Failed to create DDS participant");
    }
    return participant;
}

dds_entity_t MocapMsgSubscriber::createTopic(dds_entity_t participant, const dds_topic_descriptor_t* desc, const std::string& name, const std::string& error_msg) {
    dds_entity_t topic = dds_create_topic(participant, desc, name.c_str(), nullptr, nullptr);
    if (topic < 0) {
        FRC_ERROR("[MocapMsgSubscriber.createTopic] " << error_msg);
        throw std::runtime_error("[MocapMsgSubscriber.createTopic] Failed to create DDS topic: " + name);
    }
    return topic;
}

dds_entity_t MocapMsgSubscriber::createReader(dds_entity_t participant, dds_entity_t topic, void (*cb)(dds_entity_t, void*), const std::string& error_msg) {
    dds_qos_t* qos = dds_create_qos();
    dds_qset_reliability(qos, DDS_RELIABILITY_BEST_EFFORT, 0);
    dds_qset_history(qos, DDS_HISTORY_KEEP_LAST, 1);
    dds_qset_resource_limits(qos, 1, 1, 1);

    dds_listener_t* listener = dds_create_listener(this);
    dds_lset_data_available(listener, cb);

    dds_entity_t reader = dds_create_reader(participant, topic, qos, listener);

    dds_delete_qos(qos);
    dds_delete_listener(listener);

    if (reader < 0) {
        FRC_ERROR("[MocapMsgSubscriber.createReader] " << error_msg);
        throw std::runtime_error("[MocapMsgSubscriber.createReader] Failed to create DDS reader");
    }

    return reader;
}

MocapMsgSubscriber::MocapMsgSubscriber(std::shared_ptr<const BaseRobotConfig> cfg,
                                       bool enable_body,
                                       bool enable_hand,
                                       bool enable_cmd,
                                       bool enable_head_gimbal,
                                       const std::string& mocapue_msg_version,
                                       const std::string& bone_version)
    :cfg_(cfg),
     enable_body_(enable_body),
     enable_hand_(enable_hand),
     enable_cmd_(enable_cmd),
     enable_head_gimbal_(enable_head_gimbal),
     mocapue_msg_version_(mocapue_msg_version),
     robot_cfg_(cfg->getRobotConfig(cfg->robot_name)),
     expected_bone_version_(bone_version)
{
    RuntimeStatus::instance().setMocapBoneVersion(expected_bone_version_);
    std::string error_msg;
    error_msg = "predefine:failed_create_dds_participant";
    // --- create common participant ---
    participant_ = createParticipant(cfg_->mocap_domain_id, error_msg);
    
    // body pose topic
    if(enable_body_) {   
        local_participant_ = createParticipant(cfg_->local_mocap_domain_id, error_msg);
        if (mocapue_msg_version_ == "v1") {
            error_msg = "predefine:failed_create_dds_topic";
            topic_    = createTopic(participant_, &MocapUE_Msg_desc, cfg_->mocap_ue5_topic, error_msg);
            error_msg = "predefine:failed_create_dds_reader";
            reader_   = createReader(participant_, topic_, &MocapMsgSubscriber::onMsgV1Available, error_msg); 

            error_msg     = "predefine:failed_create_dds_topic";
            local_topic_  = createTopic(local_participant_, &MocapUE_Msg_desc, cfg_->mocap_local_topic, error_msg);
            error_msg     = "predefine:failed_create_dds_reader";
            local_reader_ = createReader(local_participant_, local_topic_, &MocapMsgSubscriber::onLocalMsgV1Available, error_msg); 
        } else if (mocapue_msg_version_ == "v2") {
            error_msg = "predefine:failed_create_dds_topic";
            topic_    = createTopic(participant_, &MocapUE_MsgV2_desc, cfg_->mocap_ue5_topic, error_msg);
            error_msg = "predefine:failed_create_dds_reader";
            reader_   = createReader(participant_, topic_, &MocapMsgSubscriber::onMsgV2Available, error_msg); 

            error_msg     = "predefine:failed_create_dds_topic";
            local_topic_  = createTopic(local_participant_, &MocapUE_MsgV2_desc, cfg_->mocap_local_topic, error_msg);
            error_msg     = "predefine:failed_create_dds_reader";
            local_reader_ = createReader(local_participant_, local_topic_, &MocapMsgSubscriber::onLocalMsgV2Available, error_msg); 
        } else {
            error_msg = "Unsupported mocap ue msg version: " + mocapue_msg_version_;
            FRC_ERROR("[MocapMsgSubscriber.Const] " << error_msg);
            throw std::runtime_error("[MocapMsgSubscriber.Const] " + error_msg);
        }
        FRC_INFO("[MocapMsgSubscriber.Const] Create Mocap Subscriber with mocap msg version: " << mocapue_msg_version_ << ", with bone version: " << expected_bone_version_);
    }

    // hand topic
    const auto& hand_cfg = cfg_->getHandsConfig(cfg_->hands_type);
    if(enable_hand_ && hand_cfg.hands_num > 0) {
        error_msg    = "predefine:failed_create_dds_hand_topic";
        hand_topic_  = createTopic(participant_, &MocapUEHandData_Msg_desc, cfg_->mocap_ue5_hands_topic, error_msg);
        error_msg    = "predefine:failed_create_dds_hand_reader";
        hand_reader_ = createReader(participant_, hand_topic_, &MocapMsgSubscriber::onHandAvailable, error_msg);
    }

    // CMD Topic
    if(enable_cmd_) {
        error_msg    = "predefine:failed_create_dds_cmd_topic";
        cmd_topic_   = createTopic(participant_, &MocapUECMDData_Msg_desc, cfg_->mocap_ue5_cmd_topic, error_msg);
        error_msg    = "predefine:failed_create_dds_cmd_reader";
        cmd_reader_  = createReader(participant_, cmd_topic_, &MocapMsgSubscriber::onCmdAvailable, error_msg);
    }

    // Head gimbal Topic
    if(enable_head_gimbal_) {
        error_msg           = "predefine:failed_create_dds_head_gimbal_topic";
        head_gimbal_topic_  = createTopic(participant_, &MocapUEHeadGimbalData_Msg_desc, cfg_->mocap_ue5_head_gimbal_topic, error_msg);
        error_msg           = "predefine:failed_create_dds_head_gimbal_reader";
        head_gimbal_reader_ = createReader(participant_, head_gimbal_topic_, &MocapMsgSubscriber::onHeadGimbalAvailable, error_msg);
    }

    waitForInit();

#ifdef USE_MUJOCO
    //init mujoco
    model_ = mj_loadXML(cfg_->getXMLPath("box").c_str(), nullptr, error, 1000);  
    if (!model_) FRC_ERROR("[MocapMsgSubscriber.Const] predefine:load_xml_model_error" << error << "/n");
    data_ = mj_makeData(model_); 
#endif
}

void MocapMsgSubscriber::waitForInit() {
    // Init wait
    if (enable_body_) {
        FRC_INFO("[MocapMsgSubscriber.waitForInit] predefine:waiting_mocap_publisher");
        RuntimeStatus::instance().setPhase(RuntimePhase::WaitingMocapBodyData);
    }
    const auto& hand_cfg = cfg_->getHandsConfig(cfg_->hands_type);
    if (enable_hand_ && hand_cfg.hands_num > 0) FRC_INFO("[MocapMsgSubscriber.waitForInit] predefine:waiting_mocap_hands_publisher");

    if (enable_body_) {
#ifdef USE_WEBCTRL
        if(cfg_->enable_webctrl){
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            if (first_msg_received_ == false) FRC_ERROR("[MocapMsgSubscriber.waitForInit] predefine:failed_find_mocap_data");
        }
#endif
        std::unique_lock<std::mutex> lk(init_mutex_);
        init_cv_.wait(lk, [&]() { return first_msg_received_; });  

        if (mocapue_msg_version_ == "v2") {
            MocapUE_MsgV2 first_msg_v2{};
            if (enable_local_ctrl_) {
                std::lock_guard<std::mutex> lock(body_local_msg_mutex_);
                first_msg_v2 = last_local_msg_v2_;
            } else {
                std::lock_guard<std::mutex> lock(body_msg_mutex_);
                first_msg_v2 = last_msg_v2_;
            }

            const std::string received_bone_version(
                first_msg_v2.bone_version,
                std::find(first_msg_v2.bone_version,
                          first_msg_v2.bone_version + sizeof(first_msg_v2.bone_version), '\0'));
            if (received_bone_version != expected_bone_version_) {
                FRC_ERROR("[MocapMsgSubscriber.waitForInit] mocap bone version mismatch: expected="
                          << expected_bone_version_ << ", received=" << received_bone_version);
                throw std::runtime_error(
                    "Mocap bone version mismatch: expected=" + expected_bone_version_ +
                    ", received=" + received_bone_version);
            }

            FRC_INFO("[MocapMsgSubscriber.waitForInit] mocap bone version matched: "
                     << received_bone_version);
        }
    }
    
    // === Only wait for hands dim > 0
    if (enable_hand_ && hand_cfg.hands_num > 0) {
        std::unique_lock<std::mutex> lk2(hand_init_mutex_);
        hand_init_cv_.wait(lk2, [&]() { return first_hand_received_; });

        // hand id and dof check
        if (last_hand_msg_.handid != hand_cfg.hand_id) {
            DBG_INFO("[MocapMsgSubscriber.waitForInit] hand info mismatch: Expected hand id "
              << hand_cfg.hand_id << " but received " << last_hand_msg_.handid
              << ", Expected hand dof " << hand_cfg.hands_num << " but received " << last_hand_msg_.dof);
            FRC_ERROR("[MocapMsgSubscriber.waitForInit] predefine:hand_info_mismatch");
            std::exit(EXIT_FAILURE);
        }
    }
}

void MocapMsgSubscriber::onMsgV1Available(dds_entity_t reader, void* arg)
{
    auto* self = static_cast<MocapMsgSubscriber*>(arg);

    MocapUE_Msg sample;
    void* samples[1] = { &sample };
    dds_sample_info_t info;

    int ret = dds_take(reader, samples, &info, 1, 1);
    if (ret > 0 && info.valid_data) {
        if(!self->isFrozen()) {
            std::lock_guard<std::mutex> lock(self->body_msg_mutex_);
            self->last_msg_ = sample;
        }
        self->has_msg_.store(true, std::memory_order_release);
        RuntimeStatus::instance().setExternalMocapConnected();
        RuntimeStatus::instance().setExternalMocapFrame(sample);

        if (!self->first_msg_received_) {
            std::lock_guard<std::mutex> lk(self->init_mutex_);
            self->first_msg_received_ = true;
            self->enable_local_ctrl_ = false;
            RuntimeStatus::instance().setActiveMocapSource(MocapSource::External);
            self->init_cv_.notify_all();
            FRC_HIGHLIGHT("[MocapMsgSubscriber.onMsgV1Available] predefine:first_mocap_data_received");
        }
    }
}

void MocapMsgSubscriber::onMsgV2Available(dds_entity_t reader, void* arg)
{
    auto* self = static_cast<MocapMsgSubscriber*>(arg);

    MocapUE_MsgV2 sample;
    void* samples[1] = { &sample };
    dds_sample_info_t info;

    int ret = dds_take(reader, samples, &info, 1, 1);
    if (ret > 0 && info.valid_data) {
        if(!self->isFrozen()) {
            std::lock_guard<std::mutex> lock(self->body_msg_mutex_);
            self->last_msg_v2_ = sample;
        }
        self->has_msg_v2_.store(true, std::memory_order_release);
        RuntimeStatus::instance().setExternalMocapConnected();
        RuntimeStatus::instance().setExternalMocapFrame(sample);

        if (!self->first_msg_received_) {
            std::lock_guard<std::mutex> lk(self->init_mutex_);
            self->first_msg_received_ = true;
            self->enable_local_ctrl_ = false;
            RuntimeStatus::instance().setActiveMocapSource(MocapSource::External);
            self->init_cv_.notify_all();
            FRC_HIGHLIGHT("[MocapMsgSubscriber.onMsgV2Available] predefine:first_mocap_data_received");
        }
    }
}

void MocapMsgSubscriber::onLocalMsgV1Available(dds_entity_t reader, void* arg)
{
    auto* self = static_cast<MocapMsgSubscriber*>(arg);

    MocapUE_Msg sample;
    void* samples[1] = { &sample };
    dds_sample_info_t info;

    int ret = dds_take(reader, samples, &info, 1, 1);
    if (ret > 0 && info.valid_data) {
        if(!self->isFrozen()) {
            std::lock_guard<std::mutex> lock(self->body_local_msg_mutex_);
            self->last_local_msg_ = sample;
        }
        self->has_local_msg_.store(true, std::memory_order_release);
        RuntimeStatus::instance().setInternalMocapConnected();
        RuntimeStatus::instance().setInternalMocapFrame(sample);

        if (!self->first_msg_received_) {
            std::lock_guard<std::mutex> lk(self->init_mutex_);
            self->first_msg_received_ = true;
            self->enable_local_ctrl_ = true;
            RuntimeStatus::instance().setActiveMocapSource(MocapSource::Internal);
            self->init_cv_.notify_all();
            FRC_HIGHLIGHT("[MocapMsgSubscriber.onLocalMsgV1Available] predefine:first_local_mocap_data_received");
        }
    }
}

void MocapMsgSubscriber::onLocalMsgV2Available(dds_entity_t reader, void* arg)
{
    auto* self = static_cast<MocapMsgSubscriber*>(arg);

    MocapUE_MsgV2 sample;
    void* samples[1] = { &sample };
    dds_sample_info_t info;

    int ret = dds_take(reader, samples, &info, 1, 1);
    if (ret > 0 && info.valid_data) {
        if(!self->isFrozen()) {
            std::lock_guard<std::mutex> lock(self->body_local_msg_mutex_);
            self->last_local_msg_v2_ = sample;
        }
        self->has_local_msg_v2_.store(true, std::memory_order_release);
        RuntimeStatus::instance().setInternalMocapConnected();
        RuntimeStatus::instance().setInternalMocapFrame(sample);

        if (!self->first_msg_received_) {
            std::lock_guard<std::mutex> lk(self->init_mutex_);
            self->first_msg_received_ = true;
            self->enable_local_ctrl_ = true;
            RuntimeStatus::instance().setActiveMocapSource(MocapSource::Internal);
            self->init_cv_.notify_all();
            FRC_HIGHLIGHT("[MocapMsgSubscriber.onLocalMsgV2Available] predefine:first_local_mocap_data_received");
        }
    }
}

void MocapMsgSubscriber::onHandAvailable(dds_entity_t reader, void* arg)
{
    auto* self = static_cast<MocapMsgSubscriber*>(arg);

    MocapUEHandData_Msg sample;
    void* samples[1] = { &sample };
    dds_sample_info_t info;

    int ret = dds_take(reader, samples, &info, 1, 1);
    if (ret > 0 && info.valid_data) {

        self->last_hand_msg_ = sample;
        self->has_hand_msg_.store(true, std::memory_order_release);

        if (!self->first_hand_received_) {
            std::lock_guard<std::mutex> lk(self->hand_init_mutex_);
            self->first_hand_received_ = true;
            self->hand_init_cv_.notify_all();
            FRC_HIGHLIGHT("[MocapMsgSubscriber.onHandAvailable] predefine:first_mocap_hands_data_received");
        }
    }
}

void MocapMsgSubscriber::onCmdAvailable(dds_entity_t reader, void* arg)
{
    auto* self = static_cast<MocapMsgSubscriber*>(arg);

    MocapUECMDData_Msg sample;
    void* samples[1] = { &sample };
    dds_sample_info_t info;

    int ret = dds_take(reader, samples, &info, 1, 1);
    if (ret > 0 && info.valid_data) {
        self->last_cmd_msg_ = sample;
        self->has_cmd_msg_.store(true, std::memory_order_release);

        int idx = self->cfg_->robot_id - 1;
        if(idx >= 0) {
            bool freeze = (sample.staticmodel[idx] == 1 && sample.xkey[idx] == 1);
            self->setFreezeMocap(freeze);
        }     
    }
}

void MocapMsgSubscriber::onHeadGimbalAvailable(dds_entity_t reader, void* arg)
{
    auto* self = static_cast<MocapMsgSubscriber*>(arg);

    MocapUEHeadGimbalData_Msg sample;
    void* samples[1] = { &sample };
    dds_sample_info_t info;

    int ret = dds_take(reader, samples, &info, 1, 1);
    if (ret > 0 && info.valid_data) {
        self->last_head_gimbal_msg_ = sample;
        self->has_head_gimbal_msg_.store(true, std::memory_order_release);
    }
}

MocapUE_Msg MocapMsgSubscriber::subscribeMsg(const std::string& msg_type, const CustomTypes::RobotData& raw_obs) const
{
    if(msg_type == "ue" && localReady() && enable_local_ctrl_){
        std::lock_guard<std::mutex> lock(body_local_msg_mutex_);
        return last_local_msg_;
    } else if(msg_type == "ue" && ready()){
        std::lock_guard<std::mutex> lock(body_msg_mutex_);
        return last_msg_;
    }
#ifdef USE_MUJOCO
    else if(msg_type == "self") {
        if(model_ == nullptr || data_ == nullptr) {
            FRC_CRITICAL("[MocapMsgSubscriber.subscribeMsg] predefine:mujoco_not_initialized");
            std::exit(EXIT_FAILURE);
        }

        std::fill(data_->qpos, data_->qpos + model_->nq, 0.0);
        for (int i = 0; i < 3; i++) { data_->qpos[i] = 0.0; } 
        data_->qpos[2] = cfg_->root_height;
        for (int i = 0; i < 4; i++) { data_->qpos[3 + i] = raw_obs.root_rot[i]; } 
        for (int i = 0; i < model_->nq - 7; i++) { data_->qpos[7 + i] = raw_obs.joint_pos[i]; }
        mj_kinematics(model_, data_);

        const Eigen::VectorXi& mapping = robot_cfg_.mocap15_idx;
        const int keypoints_num = mapping.size();

        MocapUE_Msg mocap_ue_msg_{};
        mocap_ue_msg_.fps = 0;
        mocap_ue_msg_.timestamp = 0;

        for(int i = 0; i < keypoints_num; i++) {
            const int body_id = mapping[i] + 1;

            const mjtNum* const body_pose = data_->xpos + 3 * body_id;
            const mjtNum* const body_quat = data_->xquat + 4 * body_id;

            const int xyz_offset = 3 * static_cast<int>(i);
            mocap_ue_msg_.xyz[xyz_offset + 0] = static_cast<float>(body_pose[0]);
            mocap_ue_msg_.xyz[xyz_offset + 1] = static_cast<float>(body_pose[1]);
            mocap_ue_msg_.xyz[xyz_offset + 2] = static_cast<float>(body_pose[2]);

            const int quat_offset = 4 * static_cast<int>(i);
            mocap_ue_msg_.wxyz[quat_offset + 0] = static_cast<float>(body_quat[0]);
            mocap_ue_msg_.wxyz[quat_offset + 1] = static_cast<float>(body_quat[1]);
            mocap_ue_msg_.wxyz[quat_offset + 2] = static_cast<float>(body_quat[2]);
            mocap_ue_msg_.wxyz[quat_offset + 3] = static_cast<float>(body_quat[3]);
        }

        return mocap_ue_msg_;
    }
#endif
    else {
        FRC_CRITICAL("[MocapMsgSubscriber.subscribeMsg] predefine:no_mocap_data_available");
        std::exit(EXIT_FAILURE);
    }
}

MocapUE_MsgV2 MocapMsgSubscriber::subscribeMsgV2(const std::string& msg_type, const CustomTypes::RobotData& raw_obs) const
{
    if(msg_type == "ue" && localReady() && enable_local_ctrl_){
        std::lock_guard<std::mutex> lock(body_local_msg_mutex_);
        return last_local_msg_v2_;
    } else if(msg_type == "ue" && ready()){
        std::lock_guard<std::mutex> lock(body_msg_mutex_);
        return last_msg_v2_;
    }
#ifdef USE_MUJOCO
    else if(msg_type == "self") {
        if(model_ == nullptr || data_ == nullptr) {
            FRC_CRITICAL("[MocapMsgSubscriber.subscribeMsgV2] predefine:mujoco_not_initialized");
            std::exit(EXIT_FAILURE);
        }

        std::fill(data_->qpos, data_->qpos + model_->nq, 0.0);
        for (int i = 0; i < 3; i++) { data_->qpos[i] = 0.0; } 
        data_->qpos[2] = cfg_->root_height;
        for (int i = 0; i < 4; i++) { data_->qpos[3 + i] = raw_obs.root_rot[i]; } 
        for (int i = 0; i < model_->nq - 7; i++) { data_->qpos[7 + i] = raw_obs.joint_pos[i]; }
        mj_kinematics(model_, data_);


        MocapUE_MsgV2 mocap_ue_msg_v2_{};
        mocap_ue_msg_v2_.fps = 0;
        mocap_ue_msg_v2_.timestamp = 0;

        if (expected_bone_version_ == "Cyborg15v1") {
            const Eigen::VectorXi& mapping = robot_cfg_.mocap15_idx;
            const int keypoints_num = mapping.size();
            std::strcpy(mocap_ue_msg_v2_.bone_version, expected_bone_version_.c_str());
            for(int i = 0; i < keypoints_num; i++) {
                const int body_id = mapping[i] + 1;

                const mjtNum* const body_pose = data_->xpos + 3 * body_id;
                const mjtNum* const body_quat = data_->xquat + 4 * body_id;

                const int xyz_offset = 3 * static_cast<int>(i);
                mocap_ue_msg_v2_.xyz[xyz_offset + 0] = static_cast<float>(body_pose[0]);
                mocap_ue_msg_v2_.xyz[xyz_offset + 1] = static_cast<float>(body_pose[1]);
                mocap_ue_msg_v2_.xyz[xyz_offset + 2] = static_cast<float>(body_pose[2]);

                const int quat_offset = 4 * static_cast<int>(i);
                mocap_ue_msg_v2_.wxyz[quat_offset + 0] = static_cast<float>(body_quat[0]);
                mocap_ue_msg_v2_.wxyz[quat_offset + 1] = static_cast<float>(body_quat[1]);
                mocap_ue_msg_v2_.wxyz[quat_offset + 2] = static_cast<float>(body_quat[2]);
                mocap_ue_msg_v2_.wxyz[quat_offset + 3] = static_cast<float>(body_quat[3]);
            }
        } else if (expected_bone_version_ == "Cyborg23v1") {
            const Eigen::VectorXi& mapping = robot_cfg_.mocap23_idx;
            const int keypoints_num = mapping.size();
            std::strcpy(mocap_ue_msg_v2_.bone_version, expected_bone_version_.c_str());
            for(int i = 0; i < keypoints_num; i++) {
                const int body_id = mapping[i] + 1;

                const mjtNum* const body_pose = data_->xpos + 3 * body_id;
                const mjtNum* const body_quat = data_->xquat + 4 * body_id;

                const int xyz_offset = 3 * static_cast<int>(i);
                mocap_ue_msg_v2_.xyz[xyz_offset + 0] = static_cast<float>(body_pose[0]);
                mocap_ue_msg_v2_.xyz[xyz_offset + 1] = static_cast<float>(body_pose[1]);
                mocap_ue_msg_v2_.xyz[xyz_offset + 2] = static_cast<float>(body_pose[2]);

                const int quat_offset = 4 * static_cast<int>(i);
                mocap_ue_msg_v2_.wxyz[quat_offset + 0] = static_cast<float>(body_quat[0]);
                mocap_ue_msg_v2_.wxyz[quat_offset + 1] = static_cast<float>(body_quat[1]);
                mocap_ue_msg_v2_.wxyz[quat_offset + 2] = static_cast<float>(body_quat[2]);
                mocap_ue_msg_v2_.wxyz[quat_offset + 3] = static_cast<float>(body_quat[3]);
            }
        } else {
            FRC_CRITICAL("[MocapMsgSubscriber.subscribeMsgV2] predefine:unsupported_bone_version");
            std::exit(EXIT_FAILURE);
        }
            
        return mocap_ue_msg_v2_;
    }
#endif
    else {
        FRC_CRITICAL("[MocapMsgSubscriber.subscribeMsgV2] predefine:no_mocap_data_available");
        std::exit(EXIT_FAILURE);
    }
}

MocapUE_Msg MocapMsgSubscriber::convertV2ToV1(const MocapUE_MsgV2& msg_v2) 
{
    MocapUE_Msg msg_v1{};
    msg_v1.fps = msg_v2.fps;
    msg_v1.timestamp = msg_v2.timestamp;

    std::copy_n(msg_v2.xyz, 15 * 3, msg_v1.xyz);
    std::copy_n(msg_v2.wxyz, 15 * 4, msg_v1.wxyz);

    return msg_v1;
}

MocapUE_Msg MocapMsgSubscriber::subscribe15Points(const std::string& msg_type, const CustomTypes::RobotData& raw_obs) const
{
    if (mocapue_msg_version_ == "v1") {
        return subscribeMsg(msg_type, raw_obs);
    }

    if (mocapue_msg_version_ == "v2") {
        return convertV2ToV1(subscribeMsgV2(msg_type, raw_obs));
    }

    throw std::runtime_error("Unspported mocap UE msg version: " + mocapue_msg_version_);
}

MocapUE_MsgV2 MocapMsgSubscriber::subscribe23Points(const std::string& msg_type, const CustomTypes::RobotData& raw_obs) const
{
    if (mocapue_msg_version_ != "v2") {
        throw std::runtime_error("23-point mocap data requires v2 DDS input");
    }

    return subscribeMsgV2(msg_type, raw_obs);
}

MocapUEHandData_Msg MocapMsgSubscriber::subscribeHand() const
{
    if (handReady()) {
        return last_hand_msg_;
    } else {
        FRC_CRITICAL("[MocapMsgSubscriber.subscribeHand] predefine:no_mocap_hand_data_available");
        std::exit(EXIT_FAILURE);
    }
}

MocapUECMDData_Msg MocapMsgSubscriber::subscribeCmd() const
{
    if (cmdReady()) {
        return last_cmd_msg_;
    } else {
        MocapUECMDData_Msg empty{};
        return empty;
    }
}

MocapUEHeadGimbalData_Msg MocapMsgSubscriber::subscribeHeadGimbal() const
{ 
    if (headGimbalReady()) {
        return last_head_gimbal_msg_;
    } else {
        MocapUEHeadGimbalData_Msg empty{};
        return empty;
    }
}

void MocapMsgSubscriber::changeSubscriberMsgSource() {
    if (enable_local_ctrl_) {
        if (ready()){
            enable_local_ctrl_ = false;
            RuntimeStatus::instance().setActiveMocapSource(MocapSource::External);
            FRC_HIGHLIGHT("[MocapMsgSubscriber.changeSubscriberMsgSource] UE5 mocap data in control");
        } else {
            FRC_WARN("[MocapMsgSubscriber.changeSubscriberMsgSource] No UE5 mocap data to switch");
        }
    } else if (!enable_local_ctrl_){
        if (localReady()){
            enable_local_ctrl_ = true;
            RuntimeStatus::instance().setActiveMocapSource(MocapSource::Internal);
            FRC_HIGHLIGHT("[MocapMsgSubscriber.changeSubscriberMsgSource] Local mocap data in control");
        } else {
            FRC_WARN("[MocapMsgSubscriber.changeSubscriberMsgSource] No local mocap data to switch");
        }
    }
    return;
}

MocapMsgSubscriber::~MocapMsgSubscriber() {
    if (reader_ > 0) dds_delete(reader_);
    if (local_reader_ >0) dds_delete(local_reader_);
    if (hand_reader_ > 0) dds_delete(hand_reader_);
    if (cmd_reader_ > 0) dds_delete(cmd_reader_);
    if (head_gimbal_reader_ > 0) dds_delete(head_gimbal_reader_);

    if (topic_ > 0) dds_delete(topic_);
    if (local_topic_ > 0) dds_delete(local_topic_);
    if (hand_topic_ > 0) dds_delete(hand_topic_);
    if (cmd_topic_ > 0) dds_delete(cmd_topic_);
    if (head_gimbal_topic_ > 0) dds_delete(head_gimbal_topic_);

    if (participant_ > 0) dds_delete(participant_);
    if (local_participant_ > 0) dds_delete(local_participant_);
}



