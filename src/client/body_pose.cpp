#include "client/body_pose.h"

BodyPose::BodyPose(std::shared_ptr<const BaseRobotConfig> cfg)
    :cfg_(cfg),
    bodypose_pub_hz_(cfg->body_pose_pub_hz),
    robot_cfg_(cfg->getRobotConfig(cfg->robot_name))
{
    // init mujoco model and data
    model_ = mj_loadXML(cfg_->getXMLPath("box").c_str(), nullptr, error, 1000);  // 替换成 G1 的 xml 路径
    if (!model_)  FRC_ERROR("[BodyPose.Const] predefine:load_xml_model_error" << error << "/n");
    data_ = mj_makeData(model_); 

    initLowStateSub();
    initHandStateSub();
}

BodyPose::~BodyPose() {
    run_bodypose_pub_.store(false);
    if (publisher_thread_.joinable()) publisher_thread_.join();

    if (data_) {
        mj_deleteData(data_);
        data_ = nullptr;
    }

    if (model_) {
        mj_deleteModel(model_);
        model_ = nullptr;
    }

    if (is_log_file_) {
        FRC_INFO("[BodyPose.~BodyPose] BodyPose log saving " << qpos_log_.size() << " frames to " << bodylog_filename_ );
        writeJsonToFile(bodylog_filename_);
    }

    fileClear();

    FRC_INFO("[BodyPose.~BodyPose] BodyPose destroyed.");
}

void BodyPose::initLowStateSub() {
    // init lowstate subscriber
    FRC_INFO("[BodyPose.initLowStateSub] Waiting for lowstate...");
    unitree_pub::ChannelFactory::Instance()->Init(cfg_->domain_id);
    if(cfg_->robot_name == "wlrobot_o1"){
        lowstate_subscriber_o1_ = std::make_unique<unitree_pub::ChannelSubscriber<agile_idl::LowState_>>(cfg_->lowstate_topic);
        lowstate_subscriber_o1_->InitChannel(
            [this](const void *message) {
                if (!is_receive_lowstate_.load()) { 
                    is_receive_lowstate_.store(true);
                    FRC_HIGHLIGHT("[BodyPose.initLowStateSub] Received first lowstate message.");
                }
                this->o1LowStateHgHandler(message);
            }, 1
        );
    } else {
        lowstate_subscriber_g1_ = std::make_unique<unitree_pub::ChannelSubscriber<unitree_hg_idl::LowState_>>(cfg_->lowstate_topic);
        lowstate_subscriber_g1_->InitChannel(
            [this](const void *message) {
                if (!is_receive_lowstate_.load()) { 
                    is_receive_lowstate_.store(true);
                    FRC_HIGHLIGHT("[BodyPose.initLowStateSub] Received first lowstate message.");
                }
                this->LowStateHgHandler(message);
            }, 1
        );
    }
}

void BodyPose::initHandStateSub() {
    // 初始化手部
    FRC_INFO("[BodyPose.initHandState] Hands type :" << cfg_->hands_type);
    hand_cfg_    = cfg_->getHandsConfig(cfg_->hands_type);
    handsDim_   = (hand_cfg_.hands_num);
    left_hand_num_dof_   = hand_cfg_.left_hand_num_dof;
    right_hand_num_dof_  = hand_cfg_.right_hand_num_dof;
    raw_hand_state_ = CustomTypes::RobotBackendRawHandState(handsDim_);
    raw_hands_state_buffer_.SetData(raw_hand_state_);

    if (hand_cfg_.hand_id == 1){
        dex3_leftHandstate_subscriber_.reset();
        dex3_rightHandstate_subscriber_.reset();

        dex3_leftHandstate_subscriber_  = std::make_unique<unitree_pub::ChannelSubscriber<dex3::HandState_>>(hand_cfg_.left_state_topic);
        dex3_leftHandstate_subscriber_->InitChannel(
            [this](const void *message) {
            this->dex3HandStateHandler(message, 0, left_hand_num_dof_);
            }, 1
        );
        dex3_rightHandstate_subscriber_ = std::make_unique<unitree_pub::ChannelSubscriber<dex3::HandState_>>(hand_cfg_.right_state_topic);
        dex3_rightHandstate_subscriber_->InitChannel(
            [this](const void *message) {
            this->dex3HandStateHandler(message, left_hand_num_dof_, right_hand_num_dof_);
            }, 1
        );
    } else if(hand_cfg_.hand_id == 2){
        wuji_leftHandstate_subscriber_.reset();
        wuji_rightHandstate_subscriber_.reset();

        wuji_leftHandstate_subscriber_  = std::make_unique<unitree_pub::ChannelSubscriber<wuji::HandState_>>(hand_cfg_.left_state_topic);
        wuji_leftHandstate_subscriber_->InitChannel(
            [this](const void *message) {
            this->wujiHandStateHandler(message, 0, left_hand_num_dof_);
            }, 1
        );
        wuji_rightHandstate_subscriber_ = std::make_unique<unitree_pub::ChannelSubscriber<wuji::HandState_>>(hand_cfg_.right_state_topic);
        wuji_rightHandstate_subscriber_->InitChannel(
            [this](const void *message) {
            this->wujiHandStateHandler(message, left_hand_num_dof_, right_hand_num_dof_);
            }, 1
        );
    } else if(hand_cfg_.hand_id == 3 ){
        inspire_handstate_subscriber_.reset();

        inspire_handstate_subscriber_  = std::make_unique<unitree_pub::ChannelSubscriber<inspire::MotorStates_>>(hand_cfg_.left_state_topic);
        inspire_handstate_subscriber_->InitChannel(
            [this](const void *message) {
            this->inspireHandStateHandler(message, 0, handsDim_);
            }, 1
        );
    } else if(hand_cfg_.hand_id == 4){
        BrainCo_leftHandstate_subscriber_.reset();
        BrainCo_rightHandstate_subscriber_.reset();

        BrainCo_leftHandstate_subscriber_  = std::make_unique<unitree_pub::ChannelSubscriber<wuji::BrainCoHandState_>>(hand_cfg_.left_state_topic);
        BrainCo_leftHandstate_subscriber_->InitChannel(
            [this](const void *message) {
            this->revo2HandStateHandler(message, 0, left_hand_num_dof_);
            }, 1
        );
        BrainCo_rightHandstate_subscriber_ = std::make_unique<unitree_pub::ChannelSubscriber<wuji::BrainCoHandState_>>(hand_cfg_.right_state_topic);
        BrainCo_rightHandstate_subscriber_->InitChannel(
            [this](const void *message) {
            this->revo2HandStateHandler(message, left_hand_num_dof_, right_hand_num_dof_);
            }, 1
        );
    }
}

void BodyPose::startPubBodyPose()
{
    if (publisher_thread_.joinable()) return;

    if (is_log_file_) initLogFile();

    // init bodypose publisher
    custom::ChannelFactory::Instance()->Init(cfg_->mocap_domain_id);
    bodypose_publisher_ = std::make_unique<custom::ChannelPublisher<WR_GAE_BodyPose_Msg>>(cfg_->body_pose_topic, &WR_GAE_BodyPose_Msg_desc);
    bodypose_publisher_->InitChannel();

    run_bodypose_pub_.store(true);
    publisher_thread_ = std::thread(&BodyPose::pubBodyPose, this);
}

MocapUE_Msg BodyPose::getRobot15MocapMsgV1() {
    MocapUE_Msg mocap_ue_msg_{};
    if (!is_receive_lowstate_.load()) return mocap_ue_msg_;
    unitree_hg_idl::LowState_ state = low_state_;
    // set mjData
    for (int i = 0; i < 3; i++) { data_->qpos[i] = 0; } // 设置机器人的世界坐标
    for (int i = 0; i < 4; i++) { data_->qpos[i+3] = state.imu_state().quaternion()[i]; } // 设置 root IMU 的四元数
    for (int i = 0; i < model_->nq - 7; i++) { data_->qpos[i+7] = state.motor_state()[i].q();  } // 这是机器人自由度的数量，g1是29
    for (int i = 0; i < model_->nv - 6; i++) { data_->qvel[i+6] = state.motor_state()[i].dq(); } // set qvel
    for (int i = 0; i < model_->nv - 6; i++) { data_->qacc[i+6] = state.motor_state()[i].ddq(); } // set qacc

    // 正向运动学
    mj_kinematics(model_, data_);

    // pub bodypose
    mocap_ue_msg_.fps = bodypose_pub_hz_;
    mocap_ue_msg_.timestamp = static_cast<int64_t>(state.tick());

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
}

MocapUE_MsgV2 BodyPose::getRobot15MocapMsgV2() {
    MocapUE_MsgV2 mocap_ue_msg_v2_{};
    if (!is_receive_lowstate_.load()) return mocap_ue_msg_v2_;
    unitree_hg_idl::LowState_ state = low_state_;
    // set mjData
    for (int i = 0; i < 3; i++) { data_->qpos[i] = 0; } // 设置机器人的世界坐标
    for (int i = 0; i < 4; i++) { data_->qpos[i+3] = state.imu_state().quaternion()[i]; } // 设置 root IMU 的四元数
    for (int i = 0; i < model_->nq - 7; i++) { data_->qpos[i+7] = state.motor_state()[i].q();  } // 这是机器人自由度的数量，g1是29
    for (int i = 0; i < model_->nv - 6; i++) { data_->qvel[i+6] = state.motor_state()[i].dq(); } // set qvel
    for (int i = 0; i < model_->nv - 6; i++) { data_->qacc[i+6] = state.motor_state()[i].ddq(); } // set qacc

    // 正向运动学
    mj_kinematics(model_, data_);

    // pub bodypose
    mocap_ue_msg_v2_.fps = bodypose_pub_hz_;
    mocap_ue_msg_v2_.timestamp = static_cast<int64_t>(state.tick());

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
    std::strcpy(mocap_ue_msg_v2_.bone_version, "Cyborg15v1");

    return mocap_ue_msg_v2_;
}

MocapUE_MsgV2 BodyPose::getRobot23MocapMsgV2() {
    MocapUE_MsgV2 mocap_ue_msg_v2_{};
    if (!is_receive_lowstate_.load()) return mocap_ue_msg_v2_;
    unitree_hg_idl::LowState_ state = low_state_;
    // set mjData
    for (int i = 0; i < 3; i++) { data_->qpos[i] = 0; } // 设置机器人的世界坐标
    for (int i = 0; i < 4; i++) { data_->qpos[i+3] = state.imu_state().quaternion()[i]; } // 设置 root IMU 的四元数
    for (int i = 0; i < model_->nq - 7; i++) { data_->qpos[i+7] = state.motor_state()[i].q();  } // 这是机器人自由度的数量，g1是29
    for (int i = 0; i < model_->nv - 6; i++) { data_->qvel[i+6] = state.motor_state()[i].dq(); } // set qvel
    for (int i = 0; i < model_->nv - 6; i++) { data_->qacc[i+6] = state.motor_state()[i].ddq(); } // set qacc

    // 正向运动学
    mj_kinematics(model_, data_);

    // pub bodypose
    mocap_ue_msg_v2_.fps = bodypose_pub_hz_;
    mocap_ue_msg_v2_.timestamp = static_cast<int64_t>(state.tick());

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
    std::strcpy(mocap_ue_msg_v2_.bone_version, "Cyborg23v2");
        
    return mocap_ue_msg_v2_;
}

void BodyPose::o1LowStateHgHandler(const void *message)
{
    const agile_idl::LowState_& msg = *(const agile_idl::LowState_ *)message;

    // LowState
    low_state_.mode_pr(msg.mode_pr());
    low_state_.mode_machine(msg.mode_machine());
    low_state_.tick(msg.sequences());

    // IMU（如果类型相同可直接赋值，否则需要逐字段）
    for (size_t i = 0; i < 4; i++) low_state_.imu_state().quaternion()[i] = msg.imu_state().quaternion()[i];

    // MotorState
    for (size_t i = 0; i < 32; ++i)
    {
        auto &dst = low_state_.motor_state()[i];
        const auto &src = msg.motor_state()[i];

        dst.mode(src.mode());
        dst.q(src.q());
        dst.dq(src.dq());
        dst.ddq(0.0f);                     // msg中没有
        dst.tau_est(src.tau_est());

        dst.temperature()[0] = static_cast<int16_t>(src.temperature());
        dst.temperature()[1] = static_cast<int16_t>(src.temperature());

        dst.vol(0.0f);                    // msg中没有
        dst.sensor()[0] = 0;
        dst.sensor()[1] = 0;

        // 如果motorstate没有定义映射，可先放err_code
        dst.motorstate(src.err_code());

        dst.reserve()[0] = 0;
        dst.reserve()[1] = 0;
        dst.reserve()[2] = 0;
        dst.reserve()[3] = 0;
    }

    // 多出来的3个电机清零
    for (size_t i = 32; i < 35; ++i)
    {
        low_state_.motor_state()[i] = unitree_hg::msg::dds_::MotorState_();
    }

    low_state_.wireless_remote() = msg.wireless_remote();

    low_state_.reserve()[0] = 0;
    low_state_.reserve()[1] = 0;
    low_state_.reserve()[2] = 0;
    low_state_.reserve()[3] = 0;

    // CRC建议重新计算，这里先置0
    low_state_.crc(0);
}

void BodyPose::LowStateHgHandler(const void *message) {
    const unitree_hg_idl::LowState_& msg = *(const unitree_hg_idl::LowState_ *)message;

    // // CRC verify
    // if (msg.crc() != unitree_tools::Crc32Core((uint32_t *)&msg, (sizeof(LowState_) >> 2) - 1)) {
    //     FRC_ERROR("[BodyPose.LowStateHgHandler] predefine:lowstate_crc_error");
    //     std::exit(1);
    //     return;
    // }
    
    low_state_ = msg;
}

void BodyPose::pubBodyPose() {
    try{
        while (!is_receive_lowstate_.load() && run_bodypose_pub_.load()) {
            std::this_thread::sleep_for( std::chrono::milliseconds(100) );
        }
        FRC_HIGHLIGHT("[BodyPose.publisherPose] Bodypose Publisher Starting ..."); 

        const auto publish_period = std::chrono::duration<double>(1.0 / bodypose_pub_hz_);
        auto next_publish_time = std::chrono::steady_clock::now();

        while(run_bodypose_pub_.load()){
            unitree_hg_idl::LowState_ state = low_state_;
            // set mjData
            for (int i = 0; i < 3; i++) { data_->qpos[i] = 0; } // 设置机器人的世界坐标
            for (int i = 0; i < 4; i++) { data_->qpos[i+3] = state.imu_state().quaternion()[i]; } // 设置 root IMU 的四元数
            for (int i = 0; i < model_->nq - 7; i++) { data_->qpos[i+7] = state.motor_state()[i].q();  } // 这是机器人自由度的数量，g1是29
            for (int i = 0; i < model_->nv - 6; i++) { data_->qvel[i+6] = state.motor_state()[i].dq(); } // set qvel
            for (int i = 0; i < model_->nv - 6; i++) { data_->qacc[i+6] = state.motor_state()[i].ddq(); } // set qacc

            // 正向运动学
            mj_kinematics(model_, data_);
        
            // write log
            if (is_log_file_ == true){
                appendData(
                    data_->qpos, model_->nq,        // 关节角度
                    data_->qvel, model_->nv,        // 关节速度
                    data_->qacc,                    // 关节加速度
                    data_->xpos, model_->nbody,     // 机器人每个 body 的位置
                    data_->xquat                   // 机器人每个 body 的四元数
                );
            }

            // pub bodypose
            WR_GAE_BodyPose_Msg bodypose_msg_;
            bodypose_msg_.fps = bodypose_pub_hz_;
            bodypose_msg_.timestamp = static_cast<int64_t>(state.tick());
            bodypose_msg_.robot_id = robot_cfg_.id;
            bodypose_msg_.robot_joint_num = model_->nq - 7;     // 这是机器人自由度的数量，g1是29

            for (int i = 0; i < bodypose_msg_.robot_joint_num; i++)     {bodypose_msg_.robot_qpos[i]        = (float)data_->qpos[i+7]; }
            for (int i = 0; i < bodypose_msg_.robot_joint_num * 3; i++) {bodypose_msg_.robot_xpos[i]        = (float)data_->xpos[i+6]; }
            for (int i = 0; i < bodypose_msg_.robot_joint_num * 4; i++) {bodypose_msg_.robot_xquat[i]       = (float)data_->xquat[i+8]; }
            for (int i = 0; i < 4; i++)                                 {bodypose_msg_.robot_rootquat[i]    = (float)data_->qpos[i+3]; }

            bodypose_msg_.hand_id = hand_cfg_.hand_id;
            bodypose_msg_.hand_joint_num = handsDim_;
            for (int i = 0; i < bodypose_msg_.hand_joint_num; i++) bodypose_msg_.hand_qpos[i] = raw_hands_state_buffer_.GetCopy().hand_pos[i];

            bodypose_publisher_->Write(bodypose_msg_);

            next_publish_time += std::chrono::duration_cast<std::chrono::steady_clock::duration>(publish_period);
            std::this_thread::sleep_until(next_publish_time);
        }
    }
        catch(const std::exception& e)
    {
        FRC_ERROR("[BodyPose.publisherPose] " << e.what());
        return;
    }
}

float BodyPose::normalize(float value, float min_val, float max_val) {
    return std::clamp( (value - min_val) / (max_val - min_val), 0.0f, 1.0f );
}

float BodyPose::normalizeInverse(float value, float min_val, float max_val) {
    return std::clamp( (max_val - value) / (max_val - min_val), 0.0f, 1.0f );
}

void BodyPose::dex3HandStateHandler(const void *message, const int pre_num_dof, const int num_dof) {
  const dex3::HandState_& msg = *(const dex3::HandState_ *)message;
  if (pre_num_dof == 0) {
    for (int i = 0; i < num_dof; ++i) {
        raw_hand_state_.hand_pos[i + pre_num_dof] =
            normalize(
                msg.motor_state()[i].q(),
                dex3_minLimits_left[i],
                dex3_maxLimits_left[i]
            );
    }
  } else {
    for (int i = 0; i < num_dof; ++i) {
        raw_hand_state_.hand_pos[i + pre_num_dof] =
            normalize(
                msg.motor_state()[i].q(),
                dex3_minLimits_right[i],
                dex3_maxLimits_right[i]
            );
    }
  }
  raw_hands_state_buffer_.SetData(raw_hand_state_);
}

void BodyPose::wujiHandStateHandler(const void *message, const int pre_num_dof, const int num_dof) {
  const wuji::HandState_& msg = *(const wuji::HandState_ *)message;
  if (pre_num_dof == 0) {
    for (int i = 0; i < num_dof; ++i) {
      raw_hand_state_.hand_pos[i + pre_num_dof] =
          normalize(
              msg.q().at(i),
              wuji_minLimits_left[i],
              wuji_maxLimits_left[i]
          );
    }
  } else {
    for (int i = 0; i < num_dof; ++i) {
      raw_hand_state_.hand_pos[i + pre_num_dof] =
          normalize(
              msg.q().at(i),
              wuji_minLimits_right[i],
              wuji_maxLimits_right[i]
          );
    }
  }
  raw_hands_state_buffer_.SetData(raw_hand_state_);
}

void BodyPose::inspireHandStateHandler(const void *message, const int pre_num_dof, const int num_dof) {
  const inspire::MotorStates_& msg = *(const inspire::MotorStates_ *)message;
  int hands_num = num_dof;
  for (int i = 0; i < hands_num; ++i) {
    int mapped_i = (i < hands_num / 2) ? (i + hands_num / 2) : (i - hands_num / 2); // swap left and right hand
    raw_hand_state_.hand_pos[i] = msg.states()[mapped_i].q();
  }
  raw_hands_state_buffer_.SetData(raw_hand_state_);
}

void BodyPose::revo2HandStateHandler(const void *message, const int pre_num_dof, const int num_dof) {
  const wuji::BrainCoHandState_& msg = *(const wuji::BrainCoHandState_ *)message;
  if (pre_num_dof == 0) {
    for (int i = 0; i < num_dof; ++i) {
      raw_hand_state_.hand_pos[i + pre_num_dof] =
          normalize(
              msg.q().at(i),
              revo2_minLimits_left[i],
              revo2_maxLimits_left[i]
          );
    }
  } else {
    for (int i = 0; i < num_dof; ++i) {
      raw_hand_state_.hand_pos[i + pre_num_dof] =
          normalize(
              msg.q().at(i),
              revo2_minLimits_right[i],
              revo2_maxLimits_right[i]
          );
    }
  }
  raw_hands_state_buffer_.SetData(raw_hand_state_);
}

void BodyPose::initLogFile() {
    std::time_t t = std::time(nullptr);
    std::tm tm{};
    localtime_r(&t, &tm);

    std::ostringstream oss;
    oss << std::put_time(&tm, "%Y-%m-%d_%H-%M-%S");

    std::filesystem::path log_dir = std::filesystem::current_path().parent_path()/ "log"/ "bodypose";

    std::error_code ec;
    std::filesystem::create_directories(log_dir, ec);

    if (ec) {
        FRC_ERROR("[BodyPose.initLogFile] failed to create log directory: " << log_dir << ", error: " << ec.message());
        bodylog_filename_ = "bodylog_data_" + oss.str() + ".log";
    } else {
        bodylog_filename_ = (log_dir / ("bodylog_data_" + oss.str() + ".log")).string();
    }

    FRC_INFO("[BodyPose.initLogFile] log file: " << bodylog_filename_);
}

void BodyPose::appendData(
    const mjtNum* qpos, int nq,
    const mjtNum* qvel, int nv,
    const mjtNum* qacc,
    const mjtNum* xpos, int nbody,
    const mjtNum* xquat)
{
    qpos_log_.emplace_back(qpos + 7, qpos + nq);
    qvel_log_.emplace_back(qvel + 6, qvel + nv);
    qacc_log_.emplace_back(qacc + 6, qacc + nv);

    xpos_log_.emplace_back(xpos + 6, xpos + nbody * 3);
    xquat_log_.emplace_back(xquat + 8, xquat + nbody * 4);

    root_qvel_log_.emplace_back(qvel + 3, qvel + 6);
    root_qacc_log_.emplace_back(qacc + 3, qacc + 6);
    root_xpos_log_.emplace_back(xpos + 3, xpos + 6);
    root_quat_log_.emplace_back(qpos + 3, qpos + 7);
}

void BodyPose::writeJsonToFile(const std::string& filename) const
{
    std::ofstream ofs(filename);
    if (!ofs.is_open()) {
        std::cerr << "Failed to open file: " << filename << "\n";
        return;
    }

    auto write2D = [&](const std::string& name,
                       const auto& data,
                       bool last)
    {
        ofs << "\"" << name << "\":[\n";
        for (size_t i = 0; i < data.size(); ++i) {
            ofs << "  [";
            for (size_t j = 0; j < data[i].size(); ++j) {
                ofs << data[i][j];
                if (j + 1 < data[i].size()) ofs << ",";
            }
            ofs << "]";
            if (i + 1 < data.size()) ofs << ",";
            ofs << "\n";
        }
        ofs << "]";
        if (!last) ofs << ",";
        ofs << "\n";
    };

    ofs << "{\n";

    write2D("qpos", qpos_log_, false);
    write2D("qvel", qvel_log_, false);
    write2D("qacc", qacc_log_, false);
    write2D("xpos", xpos_log_, false);
    write2D("xquat", xquat_log_, false);
    write2D("rootqvel", root_qvel_log_, false);
    write2D("rootqacc", root_qacc_log_, false);
    write2D("rootxpos", root_xpos_log_, false);
    write2D("rootquat", root_quat_log_, true);

    ofs << "}\n";
}

void BodyPose::fileClear()
{
    qpos_log_.clear();
    qvel_log_.clear();
    qacc_log_.clear();
    xpos_log_.clear();
    xquat_log_.clear();
    root_qvel_log_.clear();
    root_qacc_log_.clear();
    root_xpos_log_.clear();
    root_quat_log_.clear();
}