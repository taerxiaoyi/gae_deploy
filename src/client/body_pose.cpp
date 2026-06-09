#include "client/body_pose.h"

BodyPose::BodyPose(std::shared_ptr<const BaseRobotConfig> cfg)
    :cfg_(cfg)
{
    target_fps_ = cfg_->body_pose_pub_hz;

    // 初始化mojoco
    model_ = mj_loadXML(cfg_->getXMLPath("box").c_str(), nullptr, error, 1000);  // 替换成 G1 的 xml 路径
    if (!model_) {
        FRC_ERROR("[BodyPose.Const] predefine:load_xml_model_error" << error << "/n");
    }
    data_ = mj_makeData(model_); 
    last_time_ = std::chrono::steady_clock::now();

    //  初始化打印信息
    is_log_file_ = false;
    if (is_log_file_ == true){
        std::time_t t = std::time(nullptr);
        std::tm tm{};
        localtime_r(&t, &tm);
        std::ostringstream oss;
        oss << std::put_time(&tm, "%Y-%m-%d_%H-%M-%S");
        bodylog_filename_ = "bodylog_data_" + oss.str() + ".log";
    }

    // init lowstate
    FRC_INFO("[BodyPose.Const] Waiting for lowstate...");
    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id);
    bodypose_publisher_ = std::make_unique<custom::ChannelPublisher<WR_GAE_BodyPose_Msg>>(cfg->body_pose_topic, &WR_GAE_BodyPose_Msg_desc);
    bodypose_publisher_->InitChannel();
    
    ChannelFactory::Instance()->Init(cfg_->domain_id);
    lowstate_subscriber_ = std::make_unique<ChannelSubscriber<LowState_>>(cfg_->lowstate_topic);
    lowstate_subscriber_->InitChannel(
        [this](const void *message) {
          auto now = std::chrono::steady_clock::now();
          double elapsed = std::chrono::duration<double>(now - last_time_).count();
          if (is_first_pub_) { FRC_HIGHLIGHT("[BodyPose.Const] Bodypose Publisher Starting ..."); is_first_pub_ = false; } 
          if (elapsed >= 1.0 / target_fps_) {
              last_time_ = now;
              this->LowStateHgHandler(message);
          }
        }, 1
    );

    initHandState();
}

BodyPose::~BodyPose() {
    if (is_log_file_ == true){
        writeJsonToFile(bodylog_filename_);
    }
    fileClear();

    // 1. 停止订阅，防止回调触发已销毁对象
    if (lowstate_subscriber_) {
        lowstate_subscriber_.reset();  // 调用 unique_ptr 析构，停止内部线程
    }

    // 2. 停止发布器（可选，防止多线程写入）
    if (bodypose_publisher_) {
        bodypose_publisher_.reset();
    }

    // 3. 再释放 MuJoCo 资源
    if (data_) {
        mj_deleteData(data_);
        data_ = nullptr;
    }
    if (model_) {
        mj_deleteModel(model_);
        model_ = nullptr;
    }
}

void BodyPose::initHandState() {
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

        dex3_leftHandstate_subscriber_  = std::make_unique<ChannelSubscriber<dex3::HandState_>>(hand_cfg_.left_state_topic);
        dex3_leftHandstate_subscriber_->InitChannel(
            [this](const void *message) {
            this->dex3HandStateHandler(message, 0, left_hand_num_dof_);
            }, 1
        );
        dex3_rightHandstate_subscriber_ = std::make_unique<ChannelSubscriber<dex3::HandState_>>(hand_cfg_.right_state_topic);
        dex3_rightHandstate_subscriber_->InitChannel(
            [this](const void *message) {
            this->dex3HandStateHandler(message, left_hand_num_dof_, right_hand_num_dof_);
            }, 1
        );
    } else if(hand_cfg_.hand_id == 2){
        wuji_leftHandstate_subscriber_.reset();
        wuji_rightHandstate_subscriber_.reset();

        wuji_leftHandstate_subscriber_  = std::make_unique<ChannelSubscriber<wuji::HandState_>>(hand_cfg_.left_state_topic);
        wuji_leftHandstate_subscriber_->InitChannel(
            [this](const void *message) {
            this->wujiHandStateHandler(message, 0, left_hand_num_dof_);
            }, 1
        );
        wuji_rightHandstate_subscriber_ = std::make_unique<ChannelSubscriber<wuji::HandState_>>(hand_cfg_.right_state_topic);
        wuji_rightHandstate_subscriber_->InitChannel(
            [this](const void *message) {
            this->wujiHandStateHandler(message, left_hand_num_dof_, right_hand_num_dof_);
            }, 1
        );
    } else if(hand_cfg_.hand_id == 3 ){
        inspire_handstate_subscriber_.reset();

        inspire_handstate_subscriber_  = std::make_unique<ChannelSubscriber<MotorStates_>>(hand_cfg_.left_state_topic);
        inspire_handstate_subscriber_->InitChannel(
            [this](const void *message) {
            this->inspireHandStateHandler(message, 0, handsDim_);
            }, 1
        );
    } else if(hand_cfg_.hand_id == 4){
        BrainCo_leftHandstate_subscriber_.reset();
        BrainCo_rightHandstate_subscriber_.reset();

        BrainCo_leftHandstate_subscriber_  = std::make_unique<ChannelSubscriber<BrainCoHandState_>>(hand_cfg_.left_state_topic);
        BrainCo_leftHandstate_subscriber_->InitChannel(
            [this](const void *message) {
            this->revo2HandStateHandler(message, 0, left_hand_num_dof_);
            }, 1
        );
        BrainCo_rightHandstate_subscriber_ = std::make_unique<ChannelSubscriber<BrainCoHandState_>>(hand_cfg_.right_state_topic);
        BrainCo_rightHandstate_subscriber_->InitChannel(
            [this](const void *message) {
            this->revo2HandStateHandler(message, left_hand_num_dof_, right_hand_num_dof_);
            }, 1
        );
    }
}

float BodyPose::normalize(float value, float min_val, float max_val)
{
    return std::clamp(
        (value - min_val) / (max_val - min_val),
        0.0f,
        1.0f
    );
}

float BodyPose::normalizeInverse(float value, float min_val, float max_val)
{
    return std::clamp(
        (max_val - value) / (max_val - min_val),
        0.0f,
        1.0f
    );
}

void BodyPose::dex3HandStateHandler(const void *message, const int pre_num_dof, const int num_dof) {
  const dex3::HandState_& msg = *(const dex3::HandState_ *)message;
  if (pre_num_dof == 0) {
    for (int i = 0; i < num_dof; ++i) {
        if (i == 1 || i == 2) { // thumb special case
            raw_hand_state_.hand_pos[i + pre_num_dof] =
                normalizeInverse(
                    msg.motor_state()[i].q(),
                    dex3_minLimits_left[i],
                    dex3_maxLimits_left[i]
                );
        } else {
            raw_hand_state_.hand_pos[i + pre_num_dof] =
                normalize(
                    msg.motor_state()[i].q(),
                    dex3_minLimits_left[i],
                    dex3_maxLimits_left[i]
                );
        }
    }
  } else {
    for (int i = 0; i < num_dof; ++i) {
        if (i < 3) { // thumb special case
            raw_hand_state_.hand_pos[i + pre_num_dof] =
                normalize(
                    msg.motor_state()[i].q(),
                    dex3_minLimits_right[i],
                    dex3_maxLimits_right[i]
                );
        } else {
            raw_hand_state_.hand_pos[i + pre_num_dof] =
                normalizeInverse(
                    msg.motor_state()[i].q(),
                    dex3_minLimits_right[i],
                    dex3_maxLimits_right[i]
                );
        }
    }
  }
  raw_hands_state_buffer_.SetData(raw_hand_state_);
}

void BodyPose::wujiHandStateHandler(const void *message, const int pre_num_dof, const int num_dof) {
  const wuji::HandState_& msg = *(const wuji::HandState_ *)message;
  if (pre_num_dof == 0) {
    for (int i = 0; i < num_dof; ++i) {
      raw_hand_state_.hand_pos[i + pre_num_dof] =
          normalizeInverse(
              msg.q().at(i),
              wuji_minLimits_left[i],
              wuji_maxLimits_left[i]
          );
    }
  } else {
    for (int i = 0; i < num_dof; ++i) {
      raw_hand_state_.hand_pos[i + pre_num_dof] =
          normalizeInverse(
              msg.q().at(i),
              wuji_minLimits_right[i],
              wuji_maxLimits_right[i]
          );
    }
  }
  raw_hands_state_buffer_.SetData(raw_hand_state_);
}

void BodyPose::inspireHandStateHandler(const void *message, const int pre_num_dof, const int num_dof) {
  const MotorStates_& msg = *(const MotorStates_ *)message;
  int hands_num = num_dof;
  for (int i = 0; i < hands_num; ++i) {
    int mapped_i = (i < hands_num / 2) ? (i + hands_num / 2) : (i - hands_num / 2); // swap left and right hand
    raw_hand_state_.hand_pos[i] = msg.states()[mapped_i].q();
  }
  raw_hands_state_buffer_.SetData(raw_hand_state_);
}

void BodyPose::revo2HandStateHandler(const void *message, const int pre_num_dof, const int num_dof) {
  const BrainCoHandState_& msg = *(const BrainCoHandState_ *)message;
  if (pre_num_dof == 0) {
    for (int i = 0; i < num_dof; ++i) {
      raw_hand_state_.hand_pos[i + pre_num_dof] =
          normalizeInverse(
              msg.q().at(i),
              revo2_minLimits_left[i],
              revo2_maxLimits_left[i]
          );
    }
  } else {
    for (int i = 0; i < num_dof; ++i) {
      raw_hand_state_.hand_pos[i + pre_num_dof] =
          normalizeInverse(
              msg.q().at(i),
              revo2_minLimits_right[i],
              revo2_maxLimits_right[i]
          );
    }
  }
  raw_hands_state_buffer_.SetData(raw_hand_state_);
}

void BodyPose::LowStateHgHandler(const void *message) {
    const LowState_& msg = *(const LowState_ *)message;

    // // CRC verify
    // if (msg.crc() != unitree_tools::Crc32Core((uint32_t *)&msg, (sizeof(LowState_) >> 2) - 1)) {
    //     FRC_ERROR("[BodyPose.LowStateHgHandler] predefine:lowstate_crc_error");
    //     std::exit(1);
    //     return;
    // }
    
    low_state_ = msg;
    publisherPose();
}

void BodyPose::publisherPose() {
    LowState_ state = low_state_;
    try{
        // 设置mjData
        // 设置机器人的世界坐标
        for (int i = 0; i < 3; i++) { data_->qpos[i] = 0; }
        // 设置 IMU 的四元数 (qpos[3:7])
        for (int i = 3; i < 7; i++) { data_->qpos[i] = state.imu_state().quaternion()[i-3]; }
        // 假设机器人有 N 个自由度, 29
        for (int i = 7; i < model_->nq; i++) { data_->qpos[i] = state.motor_state()[i-7].q();  }
        // FRC_INFO("model_->nq: " << model_->nq);  //36

        // 设置关节速度 qvel
        for (int i = 6; i < model_->nv; i++) {
            data_->qvel[i] = state.motor_state()[i-6].dq(); 
            // std::cout << "data_->qvel[" << i << "]: " << data_->qvel[i] << std::endl;
        }
        // FRC_INFO("model_->nv: " << model_->nv);  //35

        // 设置关节加速度 qacc
        for (int i = 6; i < model_->nv; i++) {
            data_->qacc[i] = state.motor_state()[i-6].ddq();
            // std::cout << "data_->qacc[" << i << "]: " << data_->qacc[i] << std::endl;
        }   
        // FRC_INFO("model_->nbody: " << model_->nbody);  //31

        // 前向运动学
        // mj_forward(model_, data_);
        // 正向运动学，专注：仅计算正向运动学
        mj_kinematics(model_, data_);
        
        if (is_log_file_ == true){
            appendData(
                data_->qpos, model_->nq,        // 关节角度
                data_->qvel, model_->nv,        // 关节速度
                data_->qacc,                    // 关节加速度
                data_->xpos, model_->nbody,     // 机器人每个 body 的位置
                data_->xquat,                   // 机器人每个 body 的四元数
                state.imu_state().quaternion()  // IMU 的四元数
            );
        }

        WR_GAE_BodyPose_Msg bodypose_msg_;
        bodypose_msg_.fps = target_fps_;
        bodypose_msg_.timestamp = static_cast<int64_t>(state.tick());
        bodypose_msg_.robot_id = cfg_->getRobotConfig(cfg_->robot_name).id;
        bodypose_msg_.robot_joint_num = model_->nq - 7;
        // std::cout << "robot_id: " << bodypose_msg_.robot_id << std::endl;
        // std::cout << "robot_name: " << cfg_->robot_name << std::endl;

        // 输出关节角度q的值
        for (int i = 0; i < bodypose_msg_.robot_joint_num; i++) {bodypose_msg_.robot_qpos[i] = state.motor_state()[i].q(); }
        for (int i = 0; i < bodypose_msg_.robot_joint_num * 3; i++) {bodypose_msg_.robot_xpos[i] = (float)data_->xpos[i + 6]; }
        for (int i = 0; i < bodypose_msg_.robot_joint_num * 4; i++) {bodypose_msg_.robot_xquat[i] = (float)data_->xquat[i + 8]; }

        // 输出imu的值
        bodypose_msg_.robot_rootquat[0] = state.imu_state().quaternion()[0];
        bodypose_msg_.robot_rootquat[1] = state.imu_state().quaternion()[1];
        bodypose_msg_.robot_rootquat[2] = state.imu_state().quaternion()[2];
        bodypose_msg_.robot_rootquat[3] = state.imu_state().quaternion()[3];
        //   std::cout << "IMU wxyz: "
        //             << bodypose_msg_.robot_rootquat[0] << " "
        //             << bodypose_msg_.robot_rootquat[1] << " "
        //             << bodypose_msg_.robot_rootquat[2] << " "
        //             << bodypose_msg_.robot_rootquat[3] << std::endl;

        // // 输出关节坐标xyz的值
        // std::vector<float>  bodypose_;
        // for (int i = 1; i < model_->nbody; i++) {
        //     const char* name = mj_id2name(model_, mjOBJ_BODY, i);
        //     mjtNum* pos = data_->xpos + 3*i;
        //     bodypose_.push_back(static_cast<float>(pos[0] - (data_->xpos + 3)[0]));
        //     bodypose_.push_back(static_cast<float>(pos[1] - (data_->xpos + 3)[1]));
        //     bodypose_.push_back(static_cast<float>(pos[2] - (data_->xpos + 3)[2]));
        // }
        // // FRC_INFO("model_->nbody: " << model_->nbody);  // 30

        // // 按映射关系把 mocap 的 15 点赋值到 g1_stickman 的对应索引位置
        // std::vector<int> mapping = {0, 2, 4, 6, 5, 8, 10, 12, 11, 17, 19, 22, 24, 26, 29};
        // for (int i = 0; i < mapping.size(); ++i) { 
        //     bodypose_msg_.xyz[3*i] =  bodypose_[3 * mapping[i]];
        //     bodypose_msg_.xyz[3*i+1] =  bodypose_[3 * mapping[i] + 1];
        //     bodypose_msg_.xyz[3*i+2] =  bodypose_[3 * mapping[i] + 2];
        // }

        // 手部信息
        bodypose_msg_.hand_id = hand_cfg_.hand_id;
        bodypose_msg_.hand_joint_num = handsDim_;
        for (int i = 0; i < bodypose_msg_.hand_joint_num; i++) bodypose_msg_.hand_qpos[i] = raw_hands_state_buffer_.GetCopy().hand_pos[i];
    
        // 发布bodypoints_msg_
        bodypose_publisher_->Write(bodypose_msg_);
    }
        catch(const std::exception& e)
    {
        FRC_ERROR("[BodyPose.publisherPose] " << e.what());
        return;
    }
}

void BodyPose::appendData(
    const mjtNum* qpos, int nq,
    const mjtNum* qvel, int nv,
    const mjtNum* qacc,
    const mjtNum* xpos, int nbody,
    const mjtNum* xquat,
    const std::array<float, 4>& quaternion_)
{
    qpos_log_.emplace_back(qpos + 7, qpos + nq);
    qvel_log_.emplace_back(qvel + 6, qvel + nv);
    qacc_log_.emplace_back(qacc + 6, qacc + nv);

    xpos_log_.emplace_back(xpos + 6, xpos + nbody * 3);
    xquat_log_.emplace_back(xquat + 8, xquat + nbody * 4);

    root_qvel_log_.emplace_back(qvel + 3, qvel + 6);
    root_qacc_log_.emplace_back(qacc + 3, qacc + 6);
    root_xpos_log_.emplace_back(xpos + 3, xpos + 6);
    root_quat_log_.emplace_back(quaternion_.begin(), quaternion_.end());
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