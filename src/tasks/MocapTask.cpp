// tasks/MocapTask.cpp
#include "tasks/MocapTask.h"

MocapTask::MocapTask(std::shared_ptr<const BaseRobotConfig> cfg,
                     const std::string& device,
                     const std::string& hands_type,
                     const std::string& inference_engine_type,
                     const std::string& precision)
      : BaseTask(cfg, std::make_shared<MocapTaskCfg>(cfg), device, inference_engine_type, precision, true)
{
    FRC_INFO("[MocapTask.Const] MocapTask Created!");
    mocap_cfg_ = dynamic_cast<const MocapTaskCfg*>(task_cfg_.get());
    if(!mocap_cfg_){
        FRC_ERROR("[MocapTask.Const] MocapTask requires MocapTaskCfg");
        throw std::runtime_error("MocapTask requires MocapTaskCfg");
    }
    BaseTask::reset(mocap_cfg_->mocap_quat_init_);
    DBG_INFO("[MocapTask.Const] MocapTask policy version: " << mocap_cfg_->version_);
    DBG_INFO("[MocapTask.Const] Mocap UE msg version: " << mocap_cfg_->mocap_ue_msg_verson_);

    // 1. get track_keypoints index
    const auto& body_names            = mocap_cfg_->robot_cfg_.body_names;
    const auto& track_keypoints_names = mocap_cfg_->robot_cfg_.track_keypoints_names;

    std::vector<int> temp_indices;
    for (const auto& name : track_keypoints_names) {
        auto it = std::find(body_names.begin(), body_names.end(), name);
        if (it != body_names.end()) {
            temp_indices.push_back(static_cast<int>(std::distance(body_names.begin(), it)));
        } else {
            throw std::runtime_error("Body name not found in BODY_NAMES: " + name);
        }
    }
    // convert into Eigen::VectorXi
    track_keypoints_indices_ = Eigen::Map<Eigen::VectorXi>(temp_indices.data(), static_cast<int>(temp_indices.size()));

    // 2. create mask_ vector
    int n_bodies = static_cast<int>(body_names.size());
    mask_ = Eigen::VectorXf::Zero(n_bodies);
    for (int i = 0; i < track_keypoints_indices_.size(); ++i) mask_[track_keypoints_indices_[i]] = 1.0f;
    DBG_INFO("[MocapTask.Const] Mask: " << mask_.transpose());

    // 3. create mocap receiver
    mocap_receiver_ = std::make_unique<MocapMsgSubscriber>(cfg, true, true, 
                                                           cfg_->enable_mocap_cmd_control, 
                                                           cfg_->enable_head_gimbal_control,
                                                           mocap_cfg_->mocap_ue_msg_verson_,
                                                           mocap_cfg_->bone_version_);

    // 4. used for MocapTask with hands
    // initialize left_wrist_ids_
    std::vector<int> temp_left;
    for (const auto& name : mocap_cfg_->robot_cfg_.left_wrist_names) {
        auto it = std::find(body_names.begin(), body_names.end(), name);
        if (it != body_names.end()) {
            temp_left.push_back(static_cast<int>(std::distance(body_names.begin(), it)) - 1);
        } else {
            throw std::runtime_error("Missing body name: " + name);
        }
    }
    left_wrist_ids_ = Eigen::Map<Eigen::VectorXi>(temp_left.data(), static_cast<int>(temp_left.size()));

    // initialize right_wrist_ids_
    std::vector<int> temp_right;
    for (const auto& name : mocap_cfg_->robot_cfg_.right_wrist_names) {
        auto it = std::find(body_names.begin(), body_names.end(), name);
        if (it != body_names.end()) {
            temp_right.push_back(static_cast<int>(std::distance(body_names.begin(), it)) - 1);
        } else {
            throw std::runtime_error("Missing body name: " + name);
        }
    }
    right_wrist_ids_ = Eigen::Map<Eigen::VectorXi>(temp_right.data(), static_cast<int>(temp_right.size()));

    // 5. initialize flags vector 
#ifdef USE_WEBCTRL
    if(cfg_->enable_webctrl) {
        flags_ = Eigen::VectorXf::Ones(mocap_cfg_->num_flags);
    } else 
#endif    
    {
        flags_ = Eigen::VectorXf::Zero(mocap_cfg_->num_flags);
    }

    initMocapUsedMsgPublisher();
}

void MocapTask::initMocapUsedMsgPublisher() {
  if(!cfg_->enable_collection_pub) return;
  custom::ChannelFactory::Instance()->Init(cfg_->mocap_domain_id);
  mocap_used_msg_publisher_ = std::make_unique<custom::ChannelPublisher<MocapUE_Msg>>(cfg_->mocap_ue5_response_topic, &MocapUE_Msg_desc);
  mocap_used_msg_publisher_->InitChannel();

  collection_body_frame_publisher_ = std::make_unique<custom::ChannelPublisher<CollectionBodyFrame_Msg>>(cfg_->collection_body_frame_topic, &CollectionBodyFrame_Msg_desc);
  collection_body_frame_publisher_->InitChannel();
}

void MocapTask::publishCollectionBodyFrame(const MocapUE_Msg& mocapue_msg, const CustomTypes::RobotData& raw_obs) {
  if(!cfg_->enable_collection_pub) return;
  mocap_used_msg_publisher_->Write(mocapue_msg);

  CollectionBodyFrame_Msg msg {};
  constexpr int joint_capacity = sizeof(msg.robot_state.joint_pos) / sizeof(msg.robot_state.joint_pos[0]);
  if (acDim <= 0 || acDim > joint_capacity || raw_obs.joint_pos.size() < acDim || raw_obs.joint_vel.size() < acDim) {
    return;
  }

  msg.robot_state.dof = acDim;
  std::copy_n(raw_obs.root_rot.data(), 4, msg.robot_state.imu.quat);
  std::copy_n(raw_obs.root_lin_acc.data(), 3, msg.robot_state.imu.accel);
  std::copy_n(raw_obs.root_ang_vel.data(), 3, msg.robot_state.imu.gyro);

  std::copy_n(raw_obs.joint_pos.data(), acDim, msg.robot_state.joint_pos);
  std::copy_n(raw_obs.joint_vel.data(), acDim, msg.robot_state.joint_vel);

  msg.frame_id  = frame_id++;
  msg.timestamp = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();

  msg.mocap.fps = mocapue_msg.fps;
  msg.mocap.timestamp = mocapue_msg.timestamp;

  constexpr char bone_version[] = "Cyborg15v1";
  static_assert(sizeof(bone_version) <= sizeof(msg.mocap.bone_version), "Bone version exceeds buffer capacity");
  std::copy_n(bone_version, sizeof(bone_version), msg.mocap.bone_version);
  std::copy(std::begin(mocapue_msg.xyz), std::end(mocapue_msg.xyz), msg.mocap.xyz);
  std::copy(std::begin(mocapue_msg.wxyz), std::end(mocapue_msg.wxyz), msg.mocap.wxyz);

  collection_body_frame_publisher_->Write(msg);
}

void MocapTask::publishCollectionBodyFrame(const MocapUE_MsgV2& mocapue_msg, const CustomTypes::RobotData& raw_obs) {
  if(!cfg_->enable_collection_pub) return;
  // mocap_used_msg_publisher_->Write(mocapue_msg);

  CollectionBodyFrame_Msg msg {};
  constexpr int joint_capacity = sizeof(msg.robot_state.joint_pos) / sizeof(msg.robot_state.joint_pos[0]);
  if (acDim <= 0 || acDim > joint_capacity || raw_obs.joint_pos.size() < acDim || raw_obs.joint_vel.size() < acDim) {
    return;
  }

  msg.robot_state.dof = acDim;
  std::copy_n(raw_obs.root_rot.data(), 4, msg.robot_state.imu.quat);
  std::copy_n(raw_obs.root_lin_acc.data(), 3, msg.robot_state.imu.accel);
  std::copy_n(raw_obs.root_ang_vel.data(), 3, msg.robot_state.imu.gyro);

  std::copy_n(raw_obs.joint_pos.data(), acDim, msg.robot_state.joint_pos);
  std::copy_n(raw_obs.joint_vel.data(), acDim, msg.robot_state.joint_vel);

  msg.frame_id  = frame_id++;
  msg.timestamp = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
  msg.mocap     = mocapue_msg;

  collection_body_frame_publisher_->Write(msg);
}

void MocapTask::resolveKeyboardInput(char key, CustomTypes::RobotData &robotData) {
    if(cfg_->enable_webctrl == false && mocap_cfg_->version_ < 3){
        if (key == 't') {
            if (flags_.isZero(1e-6)) {
                flags_.setOnes();
                FRC_INFO("[MocapTask.resolveKeyboardInput] predefine:gamepad_x_release");
            } else {
                flags_.setZero();
                FRC_INFO("[MocapTask.resolveKeyboardInput] predefine:gamepad_x_press");
            }
        }
    }

    if(mocap_cfg_->version_ == 3){
        if (key == 'u') {
            int old_lag = lag_value_;
            lag_value_ = std::clamp(lag_value_ + 1, mocap_cfg_->lag_shift_min_, mocap_cfg_->lag_shift_max_);
            flags_[0] = static_cast<float>(lag_value_);
            FRC_HIGHLIGHT("[MocapTask.resolveKeyboardInput] key u, lag: "
                        << old_lag << " -> " << lag_value_
                        << ", range: [" << mocap_cfg_->lag_shift_min_
                        << ", " << mocap_cfg_->lag_shift_max_ << "]"
                        << ", flags: " << flags_.transpose());
        }

        if (key == 'd') {
            int old_lag = lag_value_;
            lag_value_ = std::clamp(lag_value_ - 1, mocap_cfg_->lag_shift_min_, mocap_cfg_->lag_shift_max_);
            flags_[0] = static_cast<float>(lag_value_);

            FRC_HIGHLIGHT("[MocapTask.resolveKeyboardInput] key d, lag: "
                        << old_lag << " -> " << lag_value_
                        << ", range: [" << mocap_cfg_->lag_shift_min_
                        << ", " << mocap_cfg_->lag_shift_max_ << "]"
                        << ", flags: " << flags_.transpose());
        }
    }

    if(key == 'b'){
        mocap_receiver_->changeSubscriberMsgSource();
    }
}

void MocapTask::resolveGamepadInput(const CommonGamepad& gamepad, CustomTypes::RobotData &robotData) {
    if(mocap_cfg_->version_ < 3) {
        if(gamepad.hold_position_mode_btn.on_press){
            FRC_HIGHLIGHT("[MocapTask.resolveGamepadInput] predefine:gamepad_x_press");
            flags_.setZero();
        }

        if(gamepad.hold_position_mode_btn.on_release){
            FRC_HIGHLIGHT("[MocapTask.resolveGamepadInput] predefine:gamepad_x_release");
            flags_.setOnes(); 
        }
    }

    if(mocap_cfg_->version_ == 3){
        if(gamepad.X.on_press){
            int old_lag = lag_value_;
            lag_value_ = std::clamp(lag_value_ + 1, mocap_cfg_->lag_shift_min_, mocap_cfg_->lag_shift_max_);
            flags_[0] = static_cast<float>(lag_value_);
            FRC_HIGHLIGHT("[MocapTask.resolveGamepadInput] X button, lag: "
                        << old_lag << " -> " << lag_value_
                        << ", range: [" << mocap_cfg_->lag_shift_min_
                        << ", " << mocap_cfg_->lag_shift_max_ << "]"
                        << ", flags: " << flags_.transpose());
        }

        if(gamepad.A.on_press){
            int old_lag = lag_value_;
            lag_value_ = std::clamp(lag_value_ - 1, mocap_cfg_->lag_shift_min_, mocap_cfg_->lag_shift_max_);
            flags_[0] = static_cast<float>(lag_value_);
            FRC_HIGHLIGHT("[MocapTask.resolveGamepadInput] A button, lag: "
                        << old_lag << " -> " << lag_value_
                        << ", range: [" << mocap_cfg_->lag_shift_min_
                        << ", " << mocap_cfg_->lag_shift_max_ << "]"
                        << ", flags: " << flags_.transpose());
        }
    }

    if(gamepad.B.on_press){
        mocap_receiver_->changeSubscriberMsgSource();
    }
}

void MocapTask::resolveMocaUECMD() {
    if(cfg_->enable_webctrl == false){
        static bool last_pressed = false;
        auto cmdMsg = mocap_receiver_->subscribeCmd();
        int idx = cfg_->robot_id - 1;
        if (idx < 0) return;

        int key = cmdMsg.xkey[idx]; 
        bool pressed = (key != 0);

        if (pressed && !last_pressed) {
            FRC_HIGHLIGHT("[MocapTask.resolveMocaUECMD] predefine:gamepad_x_press");
            flags_.setZero();
        }

        if (!pressed && last_pressed) {
            FRC_HIGHLIGHT("[MocapTask.resolveMocaUECMD] predefine:gamepad_x_release");
            flags_.setOnes();
        }
        last_pressed = pressed;
    }
}

void MocapTask::resolveSelfObservation(const CustomTypes::RobotData& raw_obs) {
    resolveMocaUECMD();
    if (mocap_cfg_->version_ >=1 && mocap_cfg_->version_ <=4) {
        BaseTask::resolveSelfObservation(raw_obs);

        // 1. compute heading
        float heading;
#ifdef USE_WEBCTRL
        if(cfg_->enable_webctrl) {
            heading = tools::getHeadingFromQuat(raw_obs.root_rot, false);
        } else 
#endif    
        {
            heading = tools::getHeadingFromQuat(raw_obs.root_rot, is_warm_up_);
        }
        float scaled_heading = heading * mocap_cfg_->self_obs_scale_heading_;
        int shift_len = flags_.size() + 1; // N flags + 1 heading
        // 2. shift existing observation backwards by shift_len
        for (int i = observation.size() - 1; i >= shift_len; --i) observation(i) = observation(i - shift_len);
        // 3. insert flags
        for (int i = 0; i < flags_.size(); ++i) observation(i) = flags_(i);
        // 4. insert heading after flags
        observation(flags_.size()) = scaled_heading;
    } else if (mocap_cfg_->version_ == 5) {
        resolveSelfObservationV5(raw_obs); // overwite base self observation logic

        // 1. compute shift len
        int shift_len = flags_.size(); // N flags 
        // 2. shift existing observation backwards by shift_len
        for (int i = observation.size() - 1; i >= shift_len; --i) observation(i) = observation(i - shift_len);
        // 3. insert flags
        for (int i = 0; i < flags_.size(); ++i) observation(i) = flags_(i);
    }
}

void MocapTask::resolveSelfObservationV5(const CustomTypes::RobotData& raw_obs) {
    Eigen::Vector4f root_rot            = raw_obs.root_rot;
    Eigen::Vector3f root_ang_vel_b      = raw_obs.root_ang_vel;
    Eigen::VectorXf joint_pos           = raw_obs.joint_pos;
    Eigen::VectorXf joint_vel           = raw_obs.joint_vel;
    Eigen::VectorXf last_action_scaled  = actionPrev;

    observation.segment(0, 4)             = root_rot;
    observation.segment(4, 3)             = root_ang_vel_b;
    observation.segment(7, acDim)         = joint_pos(cfg_->env2actor);
    observation.segment(7 + acDim, acDim) = joint_vel(cfg_->env2actor);
    if (is_warm_up_) observation.segment(7 + 2 * acDim, acDim) = (raw_obs.joint_pos - task_cfg_->default_angles)(cfg_->env2actor);
    else observation.segment(7 + 2 * acDim, acDim) = last_action_scaled;
}

void MocapTask::resolveTaskObservation(const CustomTypes::RobotData& raw_obs) {
    const bool use_self_mocap = is_warm_up_ && cfg_->enable_warmup_imitate_self_mocap;
    int self_obs_len = static_cast<int>(flags_.size() + 1 + 3 + mocap_cfg_->robot_cfg_.body_size * 3);
    if (mocap_cfg_->version_ == 5) self_obs_len = static_cast<int>(flags_.size() + 4 + mocap_cfg_->robot_cfg_.body_size * 3);

    if (mocap_cfg_->version_ >= 1 && mocap_cfg_->version_ <= 3) {
        const auto msg15 = use_self_mocap
            ? mocap_receiver_->subscribe15Points("self", raw_obs)
            : mocap_receiver_->subscribe15Points();
        publishCollectionBodyFrame(msg15, raw_obs);

        if (mocap_cfg_->version_ == 1) {
            resolveTaskObservationV1(self_obs_len, msg15);
        } else {
            resolveTaskObservationV2_3(self_obs_len, msg15);
        }
    } else if (mocap_cfg_->version_ == 4 || mocap_cfg_->version_ == 5) {
        const auto msg23 = use_self_mocap
            ? mocap_receiver_->subscribe23Points("self", raw_obs)
            : mocap_receiver_->subscribe23Points();
            
        publishCollectionBodyFrame(msg23, raw_obs);
        resolveTaskObservationV4_5(self_obs_len, msg23);
    } else {
        FRC_ERROR("[MocapTask.resolveTaskObservation] Unsupported MocapTask version: " << mocap_cfg_->version_);
        throw std::runtime_error("Unsupported MocapTask version: " + std::to_string(mocap_cfg_->version_));
    }
}

void MocapTask::resolveTaskObservationV1(int self_obs_len, const MocapUE_Msg& msg) {
    // 3. Map raw mocap xyz data into a 15x3 Eigen matrix
    Eigen::Map<const Eigen::Matrix<float, 15, 3, Eigen::RowMajor>> xyz(msg.xyz, 15, 3);

    // 4. Create stickman matrix (30x3), initialized with zeros
    Eigen::Matrix<float, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> g1_stickman =
        Eigen::Matrix<float, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>::Zero(mocap_cfg_->robot_cfg_.body_size, 3);

    // 5. Copy selected rows from xyz into g1_stickman
    for (size_t i = 0; i < mocap_cfg_->robot_cfg_.dst_idx.size(); ++i) {
        g1_stickman.row(mocap_cfg_->robot_cfg_.dst_idx[i]) = xyz.row(mocap_cfg_->robot_cfg_.src_idx[i]);
    }
    
    // 6. Flatten g1_stickman (30x3 -> 90) into a vector
    Eigen::VectorXf keypoints = Eigen::Map<
        Eigen::Matrix<float, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>
    >(
        g1_stickman.data(), g1_stickman.rows() * g1_stickman.cols(), 1
    );

    // 7. Map msg.wxyz (length = 15*4) into a 15x4 matrix
    Eigen::Map<const Eigen::Matrix<float, 15, 4, Eigen::RowMajor>> wxyz(msg.wxyz);

    // Define index mapping (source rows in wxyz, destination rows in rootwrist_mat)
    std::vector<int> rw_src_idx = {0, 11, 14};
    std::vector<int> rw_dst_idx = {0, 1, 2};

    // Collect into a 3x4 matrix
    Eigen::Matrix<float, 3, 4, Eigen::RowMajor> rootwrist_mat;
    for (size_t i = 0; i < rw_dst_idx.size(); ++i) rootwrist_mat.row(rw_dst_idx[i]) = wxyz.row(rw_src_idx[i]);
    // Flatten into a 12-d vector
    Eigen::VectorXf rootwrist = Eigen::Map<Eigen::VectorXf>(rootwrist_mat.data(), rootwrist_mat.rows() * rootwrist_mat.cols(), 1);

    // 8. add root, left ankle, right ankle
    std::vector<int> ra_src_idx = {0, 3, 7};
    std::vector<int> ra_dst_idx = {0, 1, 2};

    // Collect into a 3x4 matrix
    Eigen::Matrix<float, 3, 4, Eigen::RowMajor> rootankle_mat;
    for (size_t i = 0; i < ra_dst_idx.size(); ++i) rootankle_mat.row(ra_dst_idx[i]) = wxyz.row(ra_src_idx[i]);
    // Flatten into a 12-d vector
    Eigen::VectorXf rootankle = Eigen::Map<Eigen::VectorXf>(rootankle_mat.data(), rootankle_mat.rows() * rootankle_mat.cols(), 1);

    // 9. Dimension consistency check 
    const int expected_len = observation.size();
    const int actual_len = self_obs_len + keypoints.size() + rootankle.size() + rootwrist.size() + mask_.size();

    if (expected_len != actual_len) {
        throw std::runtime_error(
            "[MocapTask.resolveTaskObservationV1] Observation dimension mismatch! "
            "Expected=" + std::to_string(expected_len) +
            ", Actual=" + std::to_string(actual_len) +
            " | self_obs=" + std::to_string(self_obs_len) +
            ", keypoints=" + std::to_string(keypoints.size()) +
            ", rootwrist=" + std::to_string(rootwrist.size()) +
            ", rootankle=" + std::to_string(rootankle.size()) +
            ", mask=" + std::to_string(mask_.size()));
    }

    // 10. Concatenate results into the observation vector 
    observation.segment(self_obs_len, keypoints.size()) = keypoints;
    observation.segment(self_obs_len + keypoints.size(), rootwrist.size()) = rootwrist;
    observation.segment(self_obs_len + keypoints.size() + rootwrist.size(), rootankle.size()) = rootankle;
    observation.tail(mask_.size()) = mask_;
}

void MocapTask::resolveTaskObservationV2_3(int self_obs_len, const MocapUE_Msg& msg) {
    // 3. Map raw mocap xyz data into a 15x3 Eigen matrix
    Eigen::Map<const Eigen::Matrix<float, 15, 3, Eigen::RowMajor>> xyz(msg.xyz, 15, 3);
    // 4. Map msg.wxyz (length = 15*4) into a 15x4 matrix
    Eigen::Map<const Eigen::Matrix<float, 15, 4, Eigen::RowMajor>> wxyz(msg.wxyz, 15, 4);

    static const int idx[11] = {0, 2, 3, 6, 7, 9, 10, 11, 12, 13, 14};

    Eigen::Matrix<float, 11, 7, Eigen::RowMajor> keypoints_matrix;

    for (int i = 0; i < 11; ++i) {
        keypoints_matrix.row(i).head<3>() = xyz.row(idx[i]);
        keypoints_matrix.row(i).tail<4>() = wxyz.row(idx[i]);
    }

    Eigen::VectorXf keypoints = Eigen::Map<Eigen::VectorXf>(keypoints_matrix.data(), keypoints_matrix.size());

    // 9. Dimension consistency check 
    const int expected_len = observation.size();
    const int actual_len = self_obs_len + keypoints.size();

    if (expected_len != actual_len) {
        throw std::runtime_error(
            "[MocapTask.resolveTaskObservationV2_3] Observation dimension mismatch! "
            "Expected=" + std::to_string(expected_len) +
            ", Actual=" + std::to_string(actual_len) +
            " | self_obs=" + std::to_string(self_obs_len) +
            ", keypoints=" + std::to_string(keypoints.size()));
    }

    // 10. Concatenate results into the observation vector 
    observation.tail(keypoints.size()) = keypoints;
}

void MocapTask::resolveTaskObservationV4_5(int self_obs_len, const MocapUE_MsgV2& msg) {
    constexpr int kKeypointNum = 23;
    constexpr int kKeypointDim = 7;

    Eigen::VectorXf keypoints(kKeypointNum * kKeypointDim);
    keypoints.setZero();

    for (int i = 0; i < kKeypointNum; ++i) {
        keypoints[i * kKeypointDim + 0] = msg.xyz[i * 3 + 0];
        keypoints[i * kKeypointDim + 1] = msg.xyz[i * 3 + 1];
        keypoints[i * kKeypointDim + 2] = msg.xyz[i * 3 + 2];

        keypoints[i * kKeypointDim + 3] = msg.wxyz[i * 4 + 0];
        keypoints[i * kKeypointDim + 4] = msg.wxyz[i * 4 + 1];
        keypoints[i * kKeypointDim + 5] = msg.wxyz[i * 4 + 2];
        keypoints[i * kKeypointDim + 6] = msg.wxyz[i * 4 + 3];
    }

    const int keypoints_len = static_cast<int>(keypoints.size());
    const int flags_len = static_cast<int>(flags_.size());
    const int old_self_obs_len = self_obs_len - flags_len;
    const int actual_len = self_obs_len + keypoints_len;

    if (observation.size() != actual_len) {
        throw std::runtime_error(
            "[MocapTask.resolveTaskObservationV4_5] Observation dimension mismatch! "
            "Expected=" + std::to_string(observation.size()) +
            ", Actual=" + std::to_string(actual_len) +
            " | self_obs=" + std::to_string(self_obs_len) +
            ", keypoints=" + std::to_string(keypoints.size())
        );
    }
    // observation.tail(keypoints.size()) = keypoints;
    observation.segment(flags_len + keypoints_len, old_self_obs_len) = observation.segment(flags_len, old_self_obs_len).eval();
    observation.segment(flags_len, keypoints_len) = keypoints;
}

CustomTypes::Action MocapTask::getAction(const CustomTypes::RobotData &robotData){
    CustomTypes::Action robotAction = BaseTask::getAction(robotData);
    return robotAction;
}

void MocapTask::reset(bool mocap_quat_init) {
    // BaseTask::reset(mocap_quat_init_);
    flags_.setZero(); // reset flags
}

void MocapTask::changeFlags() {
    flags_.setOnes();
}



