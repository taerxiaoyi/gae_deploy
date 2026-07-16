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
    if (is_log_file_) {
        std::time_t t = std::time(nullptr);
        std::tm tm{};
        localtime_r(&t, &tm);

        std::ostringstream oss;
        oss << std::put_time(&tm, "%Y-%m-%d_%H-%M-%S");

        std::filesystem::path log_dir =
            std::filesystem::current_path().parent_path()/ "log"/ "bodypose";

        std::error_code ec;
        std::filesystem::create_directories(log_dir, ec);

        if (ec) {
            std::cerr << "[BodyPose] failed to create log directory: "
                    << log_dir
                    << ", error: "
                    << ec.message()
                    << std::endl;

            // 创建失败时退回当前 build 目录
            bodylog_filename_ = "bodylog_data_" + oss.str() + ".log";
        } else {
            bodylog_filename_ = (log_dir / ("bodylog_data_" + oss.str() + ".log")).string();
        }

        std::cout << "[BodyPose] log file: " << bodylog_filename_ << std::endl;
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

    std::cout << "[BodyPose] stopping subscribers..." << std::endl;

    // 先停止会调用 publisherPose/appendData 的订阅器
    lowstate_subscriber_.reset();

    dex3_leftHandstate_subscriber_.reset();
    dex3_rightHandstate_subscriber_.reset();

    wuji_leftHandstate_subscriber_.reset();
    wuji_rightHandstate_subscriber_.reset();

    inspire_handstate_subscriber_.reset();

    BrainCo_leftHandstate_subscriber_.reset();
    BrainCo_rightHandstate_subscriber_.reset();

    // 发布器也停止
    bodypose_publisher_.reset();

    if (data_) {
        mj_deleteData(data_);
        data_ = nullptr;
    }

    if (model_) {
        mj_deleteModel(model_);
        model_ = nullptr;
    }

    // 确定没有回调继续写 vector 后，再保存
    if (is_log_file_) {
        std::cout << "[BodyPose] saving "
                  << qpos_log_.size()
                  << " frames to "
                  << bodylog_filename_
                  << std::endl;

        writeJsonToFile(bodylog_filename_);
    }

    fileClear();

    std::cout << "[BodyPose] destroyed." << std::endl;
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
    return std::clamp( (value - min_val) / (max_val - min_val), 0.0f, 1.0f );
}

float BodyPose::normalizeInverse(float value, float min_val, float max_val)
{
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
                data_->xquat,                   // 机器人每个 body 的四元数
                state.imu_state().quaternion()  // IMU 的四元数
            );
        }

        // pub bodypose
        WR_GAE_BodyPose_Msg bodypose_msg_;
        bodypose_msg_.fps = target_fps_;
        bodypose_msg_.timestamp = static_cast<int64_t>(state.tick());
        bodypose_msg_.robot_id = cfg_->getRobotConfig(cfg_->robot_name).id;
        bodypose_msg_.robot_joint_num = model_->nq - 7;     // 这是机器人自由度的数量，g1是29

        for (int i = 0; i < bodypose_msg_.robot_joint_num; i++) {bodypose_msg_.robot_qpos[i] = state.motor_state()[i].q(); }
        for (int i = 0; i < bodypose_msg_.robot_joint_num * 3; i++) {bodypose_msg_.robot_xpos[i] = (float)data_->xpos[i + 6]; }
        for (int i = 0; i < bodypose_msg_.robot_joint_num * 4; i++) {bodypose_msg_.robot_xquat[i] = (float)data_->xquat[i + 8]; }
        for (int i = 0; i < 4; i++) { bodypose_msg_.robot_rootquat[i] = state.imu_state().quaternion()[i]; }

        bodypose_msg_.hand_id = hand_cfg_.hand_id;
        bodypose_msg_.hand_joint_num = handsDim_;
        for (int i = 0; i < bodypose_msg_.hand_joint_num; i++) bodypose_msg_.hand_qpos[i] = raw_hands_state_buffer_.GetCopy().hand_pos[i];

        // // print all data
        // std::cout << "BodyPose Publisher:" << std::endl;
        // std::cout << "  FPS: " << bodypose_msg_.fps << std::endl;
        // std::cout << "  Timestamp: " << bodypose_msg_.timestamp << std::endl;
        // std::cout << "  Robot ID: " << bodypose_msg_.robot_id << std::endl;
        // std::cout << "  Robot Joint Num: " << bodypose_msg_.robot_joint_num << std::endl;

        // // bodypose_msg_.robot_qpos
        // std::cout << "  Robot Joint Positions (qpos): " << std::endl;
        // for (int i = 0; i < bodypose_msg_.robot_joint_num; i++) {
        //     std::cout << bodypose_msg_.robot_qpos[i] << " ";
        // }
        // std::cout << std::endl;

        // // bodypose_msg_.robot_xpos每三个一行
        // std::cout << " Robot Joint Positions (x, y, z):" << std::endl;
        // for (int i = 0; i < bodypose_msg_.robot_joint_num * 3; i++) {
        //     std::cout << bodypose_msg_.robot_xpos[i] << " ";
        //     if (i % 3 == 2) {
        //         std::cout << std::endl;
        //     }
        // }

        // // bodypose_msg_.robot_xquat每四个一行
        // std::cout << " Robot Joint Quaternions (w, x, y, z):" << std::endl;
        // for (int i = 0; i < bodypose_msg_.robot_joint_num * 4; i++) {
        //     std::cout << bodypose_msg_.robot_xquat[i] << " ";
        //     if (i % 4 == 3) {
        //         std::cout << std::endl;
        //     }
        // }

        // // bodypose_msg_.robot_rootquat
        // std::cout << "  Robot Root Quaternion: ";
        // for (int i = 0; i < 4; i++) {
        //     std::cout << bodypose_msg_.robot_rootquat[i] << " ";
        // }

        // robot root quaternion to euler angles
        Eigen::Quaternionf root_quat(bodypose_msg_.robot_rootquat[3], bodypose_msg_.robot_rootquat[0], bodypose_msg_.robot_rootquat[1], bodypose_msg_.robot_rootquat[2]);
        Eigen::Vector3f euler_angles = root_quat.toRotationMatrix().eulerAngles(0, 1, 2);
        std::cout << "  Robot Root Yaw Angle: " << euler_angles[2] * 180 / M_PI << std::endl;

        // // bodypose_msg_.hand_qpos
        // std::cout << "  Hand ID: " << bodypose_msg_.hand_id << std::endl;
        // std::cout << "  Hand Joint Num: " << bodypose_msg_.hand_joint_num << std::endl;
        // std::cout << "  Hand Joint Positions (qpos): ";
        // for (int i = 0; i < bodypose_msg_.hand_joint_num; i++) {
        //     std::cout << bodypose_msg_.hand_qpos[i] << " ";
        // }
        // std::cout << std::endl;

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