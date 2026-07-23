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
                                       const std::string& mocapue_msg_version)
    :cfg_(cfg),
     enable_body_(enable_body),
     enable_hand_(enable_hand),
     enable_cmd_(enable_cmd),
     enable_head_gimbal_(enable_head_gimbal),
     mocapue_msg_version_(mocapue_msg_version),
     robot_cfg_(cfg->getRobotConfig(cfg->robot_name))
{
    std::string error_msg;
    error_msg = "predefine:failed_create_dds_participant";
    // --- create body pose participant ---
    participant_ = createParticipant(cfg_->mocap_domain_id, error_msg);
    
    // body pose topic
    if(enable_body_) {   
        if (mocapue_msg_version_ == "v1") {
            error_msg = "predefine:failed_create_dds_topic";
            topic_    = createTopic(participant_, &MocapUE_Msg_desc, cfg_->mocap_ue5_topic, error_msg);
            error_msg = "predefine:failed_create_dds_reader";
            reader_   = createReader(participant_, topic_, &MocapMsgSubscriber::onMsgV1Available, error_msg); 
        } else if (mocapue_msg_version_ == "v2") {
            error_msg = "predefine:failed_create_dds_topic";
            topic_    = createTopic(participant_, &MocapUE_MsgV2_desc, cfg_->mocap_ue5_topic, error_msg);
            error_msg = "predefine:failed_create_dds_reader";
            reader_   = createReader(participant_, topic_, &MocapMsgSubscriber::onMsgV2Available, error_msg); 
        } else {
            error_msg = "Unsupported mocap ue msg version: " + mocapue_msg_version_;
            FRC_ERROR("[MocapMsgSubscriber.createParticipant] " << error_msg);
            throw std::runtime_error("[MocapMsgSubscriber.createParticipant] " + error_msg);
        }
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
    model_ = mj_loadXML(cfg_->getXMLPath("box").c_str(), nullptr, error, 1000);  // 替换成 G1 的 xml 路径
    if (!model_)  FRC_ERROR("[BodyPose.Const] predefine:load_xml_model_error" << error << "/n");
    data_ = mj_makeData(model_); 
#endif
}

void MocapMsgSubscriber::waitForInit() {
    // Init wait
    if (enable_body_) FRC_INFO("[MocapMsgSubscriber.waitForInit] predefine:waiting_mocap_publisher");
    const auto& hand_cfg = cfg_->getHandsConfig(cfg_->hands_type);
    if (enable_hand_ && hand_cfg.hands_num > 0) FRC_INFO("[MocapMsgSubscriber.waitForInit] predefine:waiting_mocap_hands_publisher");

    if (enable_body_) {
#ifdef USE_WEBCTRL
        if(cfg_->enable_webctrl){
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            if (first_msg_received_ == false) FRC_ERROR("[MocapMsgSubscriber.waitForInit] predefine:failed_find_mocap_data");
        }
#endif
        std::unique_lock<std::mutex> lk(init_mutex_);
        init_cv_.wait(lk, [&]() { return first_msg_received_; });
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
        if(!self->isFrozen()) self->last_msg_ = sample;
        self->has_msg_.store(true, std::memory_order_release);

        if (!self->first_msg_received_) {
            std::lock_guard<std::mutex> lk(self->init_mutex_);
            self->first_msg_received_ = true;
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
        if(!self->isFrozen()) self->last_msg_v2_ = sample;
        self->has_msg_v2_.store(true, std::memory_order_release);

        if (!self->first_msg_received_) {
            std::lock_guard<std::mutex> lk(self->init_mutex_);
            self->first_msg_received_ = true;
            self->init_cv_.notify_all();
            FRC_HIGHLIGHT("[MocapMsgSubscriber.onMsgV2Available] predefine:first_mocap_data_received");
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

MocapUE_Msg MocapMsgSubscriber::subscribeMsg(const std::string tag, const CustomTypes::RobotData& raw_obs) const
{
    if(ready() && tag == "ue"){
        return last_msg_;
#ifdef USE_MUJOCO
    } else if(tag == "self_robot") {
        CustomTypes::RobotData state = raw_obs;

        // set mjData
        for (int i = 0; i < 3; i++) { data_->qpos[i] = 0; } // 设置机器人的世界坐标
        for (int i = 0; i < 4; i++) { data_->qpos[i+3] = state.root_rot[i]; } // 设置 root IMU 的四元数
        for (int i = 0; i < model_->nq - 7; i++) { data_->qpos[i+7] = state.joint_pos[i];  } // 这是机器人自由度的数量，g1是29
        for (int i = 0; i < model_->nv - 6; i++) { data_->qvel[i+6] = state.joint_vel[i]; } // set qvel
        for (int i = 0; i < model_->nv - 6; i++) { data_->qacc[i+6] = 0; } // set qacc

        // 正向运动学
        mj_kinematics(model_, data_);

        MocapUE_Msg mocap_ue_msg_{};
        // pub bodypose
        mocap_ue_msg_.fps = 0;
        mocap_ue_msg_.timestamp = 0;

        const Eigen::VectorXi& idx = robot_cfg_.mocap15_idx;
        std::vector<int> mapping(idx.data(), idx.data() + idx.size());
        // 输出关节坐标xyz的值
        std::vector<float>  bodypose_xyz_;
        for (int i = 1; i < model_->nbody; i++) {
            const char* name = mj_id2name(model_, mjOBJ_BODY, i);
            mjtNum* pos = data_->xpos + 3*i;
            bodypose_xyz_.push_back(static_cast<float>(pos[0]));
            bodypose_xyz_.push_back(static_cast<float>(pos[1]));
            bodypose_xyz_.push_back(static_cast<float>(pos[2]));
        }
        for (int i = 0; i < mapping.size(); ++i) { 
            mocap_ue_msg_.xyz[3*i]      =  bodypose_xyz_[3*mapping[i]];
            mocap_ue_msg_.xyz[3*i+1]    =  bodypose_xyz_[3*mapping[i] + 1];
            mocap_ue_msg_.xyz[3*i+2]    =  bodypose_xyz_[3*mapping[i] + 2];
        }

        // 输出关节坐标wxyz的值
        std::vector<float>  bodypose_wxyz_;
        for (int i = 1; i < model_->nbody; i++) {
            const char* name = mj_id2name(model_, mjOBJ_BODY, i);
            mjtNum* pos = data_->xquat + 4*i;
            bodypose_wxyz_.push_back(static_cast<float>(pos[0]));
            bodypose_wxyz_.push_back(static_cast<float>(pos[1]));
            bodypose_wxyz_.push_back(static_cast<float>(pos[2]));
            bodypose_wxyz_.push_back(static_cast<float>(pos[3]));
        }
        for (int i = 0; i < mapping.size(); ++i) { 
            mocap_ue_msg_.wxyz[4*i]     =  bodypose_wxyz_[4*mapping[i]];
            mocap_ue_msg_.wxyz[4*i+1]   =  bodypose_wxyz_[4*mapping[i] + 1];
            mocap_ue_msg_.wxyz[4*i+2]   =  bodypose_wxyz_[4*mapping[i] + 2];
            mocap_ue_msg_.wxyz[4*i+3]   =  bodypose_wxyz_[4*mapping[i] + 3];
        }
            
        return mocap_ue_msg_;
#endif
    } else {
        FRC_CRITICAL("[MocapMsgSubscriber.subscribeMsg] predefine:no_mocap_data_available");
        std::exit(EXIT_FAILURE);
    }
}

MocapUE_MsgV2 MocapMsgSubscriber::subscribeMsgV2(const std::string tag, const CustomTypes::RobotData& raw_obs) const
{
    if(ready() && tag == "ue"){
        return last_msg_v2_;
#ifdef USE_MUJOCO
    } else if(tag == "self_robot") {
        CustomTypes::RobotData state = raw_obs;

        // set mjData
        for (int i = 0; i < 3; i++) { data_->qpos[i] = 0; } // 设置机器人的世界坐标
        for (int i = 0; i < 4; i++) { data_->qpos[i+3] = state.root_rot[i]; } // 设置 root IMU 的四元数
        for (int i = 0; i < model_->nq - 7; i++) { data_->qpos[i+7] = state.joint_pos[i];  } // 这是机器人自由度的数量，g1是29
        for (int i = 0; i < model_->nv - 6; i++) { data_->qvel[i+6] = state.joint_vel[i]; } // set qvel
        for (int i = 0; i < model_->nv - 6; i++) { data_->qacc[i+6] = 0; } // set qacc

        // 正向运动学
        mj_kinematics(model_, data_);

        MocapUE_MsgV2 mocap_ue_msg_v2_{};
        // pub bodypose
        mocap_ue_msg_v2_.fps = 0;
        mocap_ue_msg_v2_.timestamp = 0;

        const Eigen::VectorXi& idx = robot_cfg_.mocap23_idx;
        std::vector<int> mapping(idx.data(), idx.data() + idx.size());
        // 输出关节坐标xyz的值
        std::vector<float>  bodypose_xyz_;
        for (int i = 1; i < model_->nbody; i++) {
            const char* name = mj_id2name(model_, mjOBJ_BODY, i);
            mjtNum* pos = data_->xpos + 3*i;
            bodypose_xyz_.push_back(static_cast<float>(pos[0]));
            bodypose_xyz_.push_back(static_cast<float>(pos[1]));
            bodypose_xyz_.push_back(static_cast<float>(pos[2]));
        }
        for (int i = 0; i < mapping.size(); ++i) { 
            mocap_ue_msg_v2_.xyz[3*i]      =  bodypose_xyz_[3*mapping[i]];
            mocap_ue_msg_v2_.xyz[3*i+1]    =  bodypose_xyz_[3*mapping[i] + 1];
            mocap_ue_msg_v2_.xyz[3*i+2]    =  bodypose_xyz_[3*mapping[i] + 2];
        }

        // 输出关节坐标wxyz的值
        std::vector<float>  bodypose_wxyz_;
        for (int i = 1; i < model_->nbody; i++) {
            const char* name = mj_id2name(model_, mjOBJ_BODY, i);
            mjtNum* pos = data_->xquat + 4*i;
            bodypose_wxyz_.push_back(static_cast<float>(pos[0]));
            bodypose_wxyz_.push_back(static_cast<float>(pos[1]));
            bodypose_wxyz_.push_back(static_cast<float>(pos[2]));
            bodypose_wxyz_.push_back(static_cast<float>(pos[3]));
        }
        for (int i = 0; i < mapping.size(); ++i) { 
            mocap_ue_msg_v2_.wxyz[4*i]     =  bodypose_wxyz_[4*mapping[i]];
            mocap_ue_msg_v2_.wxyz[4*i+1]   =  bodypose_wxyz_[4*mapping[i] + 1];
            mocap_ue_msg_v2_.wxyz[4*i+2]   =  bodypose_wxyz_[4*mapping[i] + 2];
            mocap_ue_msg_v2_.wxyz[4*i+3]   =  bodypose_wxyz_[4*mapping[i] + 3];
        }
            
        return mocap_ue_msg_v2_;
#endif
    } else {
        FRC_CRITICAL("[MocapMsgSubscriber.subscribeMsgV2] predefine:no_mocap_data_available");
        std::exit(EXIT_FAILURE);
    }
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

MocapMsgSubscriber::~MocapMsgSubscriber() {
    if (reader_ > 0) dds_delete(reader_);
    if (hand_reader_ > 0) dds_delete(hand_reader_);
    if (cmd_reader_ > 0) dds_delete(cmd_reader_);
    if (head_gimbal_reader_ > 0) dds_delete(head_gimbal_reader_);

    if (topic_ > 0) dds_delete(topic_);
    if (hand_topic_ > 0) dds_delete(hand_topic_);
    if (cmd_topic_ > 0) dds_delete(cmd_topic_);
    if (head_gimbal_topic_ > 0) dds_delete(head_gimbal_topic_);

    if (participant_ > 0) dds_delete(participant_);
}
