// tasks/StableMocapTask.cpp
#include "tasks/StableMocapTask.h"

StableMocapTask::StableMocapTask(std::shared_ptr<const BaseRobotConfig> cfg,
                     const std::string& device,
                     const std::string& hands_type,
                     const std::string& inference_engine_type,
                     const std::string& precision)
      : BaseTask(cfg, std::make_shared<StableMocapTaskCfg>(cfg), device, inference_engine_type, precision, true)
{
    FRC_INFO("[StableMocapTask.Const] StableMocapTask Created!");
    stable_mocap_cfg_ = dynamic_cast<const StableMocapTaskCfg*>(task_cfg_.get());
    if(!stable_mocap_cfg_){
        FRC_ERROR("[StableMocapTask.Const] StableMocapTask requires StableMocapTaskCfg");
        throw std::runtime_error("StableMocapTask requires StableMocapTaskCfg");
    }
    BaseTask::reset(stable_mocap_cfg_->mocap_quat_init_);
    DBG_INFO("[StableMocapTask.Const] StableMocapTask policy version: " << stable_mocap_cfg_->version_);
    DBG_INFO("[StableMocapTask.Const] Mocap UE msg version: " << stable_mocap_cfg_->mocap_ue_msg_verson_);

    // 1. get track_keypoints index
    const auto& body_names  = stable_mocap_cfg_->robot_cfg_.body_names;
    const auto& track_names = stable_mocap_cfg_->robot_cfg_.track_keypoints_names;

    std::vector<int> temp_indices;
    for (const auto& name : track_names) {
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
    DBG_INFO("[StableMocapTask.Const] Mask: " << mask_.transpose());

    // 3. create stable mocap receiver
    stable_mocap_receiver_ = std::make_unique<MocapMsgSubscriber>(cfg, true, true, 
                                                                  cfg_->enable_mocap_cmd_control, 
                                                                  cfg_->enable_head_gimbal_control,
                                                                  stable_mocap_cfg_->mocap_ue_msg_verson_,
                                                                  stable_mocap_cfg_->bone_version_);

    // 4. used for StableMocapTask with hands
    // initialize left_wrist_ids_
    std::vector<int> temp_left;
    for (const auto& name : stable_mocap_cfg_->robot_cfg_.left_wrist_names) {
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
    for (const auto& name : stable_mocap_cfg_->robot_cfg_.right_wrist_names) {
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
        flags_ = Eigen::VectorXf::Ones(stable_mocap_cfg_->num_flags);
    } else 
#endif    
    {
        flags_ = Eigen::VectorXf::Zero(stable_mocap_cfg_->num_flags);
    }

    initMocapUsedMsgPublisher();
}

void StableMocapTask::initMocapUsedMsgPublisher() {
  if(!cfg_->enable_collection_pub) return;
  custom::ChannelFactory::Instance()->Init(cfg_->mocap_domain_id);
  mocap_used_msg_publisher_ = std::make_unique<custom::ChannelPublisher<MocapUE_Msg>>(cfg_->mocap_ue5_response_topic, &MocapUE_Msg_desc);
  mocap_used_msg_publisher_->InitChannel();

  collection_body_frame_publisher_ = std::make_unique<custom::ChannelPublisher<CollectionBodyFrame_Msg>>(cfg_->collection_body_frame_topic, &CollectionBodyFrame_Msg_desc);
  collection_body_frame_publisher_->InitChannel();
}


void StableMocapTask::publishCollectionBodyFrame(const MocapUE_Msg& mocapue_msg, const CustomTypes::RobotData& raw_obs) {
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

void StableMocapTask::resolveKeyboardInput(char key, CustomTypes::RobotData &robotData) {
    if(cfg_->enable_webctrl == false){
        if (key == 't') {
            if (flags_.isZero(1e-6)) {
                flags_.setOnes();
                FRC_INFO("[StableMocapTask.resolveKeyboardInput] predefine:gamepad_x_release");
            } else {
                flags_.setZero();
                FRC_INFO("[StableMocapTask.resolveKeyboardInput] predefine:gamepad_x_press");
            }
        }
    }

    if(key == 'b'){
        stable_mocap_receiver_->changeSubscriberMsgSource();
    }
}

void StableMocapTask::resolveGamepadInput(const CommonGamepad& gamepad, CustomTypes::RobotData &robotData) {
    if(gamepad.hold_position_mode_btn.on_press){
        FRC_HIGHLIGHT("[StableMocapTask.resolveGamepadInput] predefine:gamepad_x_press");
        flags_.setZero();
    }

    if(gamepad.hold_position_mode_btn.on_release){
        FRC_HIGHLIGHT("[StableMocapTask.resolveGamepadInput] predefine:gamepad_x_release");
        flags_.setOnes(); 
    }

    if(gamepad.B.on_press){
        stable_mocap_receiver_->changeSubscriberMsgSource();
    }
}

void StableMocapTask::resolveMocaUECMD() {
    if(cfg_->enable_webctrl == false){
        static bool last_pressed = false;
        auto cmdMsg = stable_mocap_receiver_->subscribeCmd();
        int idx = cfg_->robot_id - 1;
        if (idx < 0) return;

        int key = cmdMsg.xkey[idx]; 
        bool pressed = (key != 0);

        if (pressed && !last_pressed) {
            FRC_HIGHLIGHT("[StableMocapTask.resolveMocaUECMD] predefine:gamepad_x_press");
            flags_.setZero();
        }

        if (!pressed && last_pressed) {
            FRC_HIGHLIGHT("[StableMocapTask.resolveMocaUECMD] predefine:gamepad_x_release");
            flags_.setOnes();
        }
        last_pressed = pressed;
    }

}

void StableMocapTask::resolveSelfObservation(const CustomTypes::RobotData& raw_obs) {
    resolveMocaUECMD();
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
    float scaled_heading = heading * stable_mocap_cfg_->self_obs_scale_heading_;

    int shift_len = flags_.size() + 1; // N flags + 1 heading

    // 2. shift existing observation backwards by shift_len
    for (int i = observation.size() - 1; i >= shift_len; --i) observation(i) = observation(i - shift_len);

    // 3. insert flags
    for (int i = 0; i < flags_.size(); ++i) observation(i) = flags_(i);

    // 4. insert heading after flags
    observation(flags_.size()) = scaled_heading;

    // 5. append root_rot
    observation.segment(flags_.size() + 1 + 93, raw_obs.root_rot.size()) = raw_obs.root_rot;
}

void StableMocapTask::resolveTaskObservation(const CustomTypes::RobotData& raw_obs) {
    // 1. Length of self observation 
    const int self_obs_len = static_cast<int>(flags_.size() + 1 + 93 + raw_obs.root_rot.size());

    // 2. Receive mocap message from subscriber
    auto msg = is_warm_up_ && cfg_->enable_warmup_imitate_self_mocap ? stable_mocap_receiver_->subscribe15Points("self", raw_obs) : stable_mocap_receiver_->subscribe15Points();
    publishCollectionBodyFrame(msg, raw_obs);
    
    // 3. Map raw mocap xyz data into a 15x3 Eigen matrix
    Eigen::Map<const Eigen::Matrix<float, 15, 3, Eigen::RowMajor>> xyz(msg.xyz, 15, 3);

    // 4. Create stickman matrix (30x3), initialized with zeros
    Eigen::Matrix<float, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> g1_stickman =
        Eigen::Matrix<float, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>::Zero(30, 3);

    // 5. Copy selected rows from xyz into g1_stickman
    std::vector<int> dst_idx = {0, 4, 6, 10, 12, 17, 19, 22, 24, 26, 29};
    std::vector<int> src_idx = {0, 2, 3, 6, 7, 9, 10, 11, 12, 13, 14};

    for (size_t i = 0; i < dst_idx.size(); ++i) {
        g1_stickman.row(dst_idx[i]) = xyz.row(src_idx[i]);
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

    // 8. Dimension consistency check 
    const int expected_len = observation.size();
    const int actual_len = self_obs_len + keypoints.size() + rootwrist.size() + mask_.size();

    if (expected_len != actual_len) {
        throw std::runtime_error(
            "[StableMocapTask.resolveTaskObservation] Observation dimension mismatch! "
            "Expected=" + std::to_string(expected_len) +
            ", Actual=" + std::to_string(actual_len) +
            " | self_obs=" + std::to_string(self_obs_len) +
            ", g1_stickman=" + std::to_string(keypoints.size()) +
            ", rootwrist=" + std::to_string(rootwrist.size()) +
            ", mask=" + std::to_string(mask_.size()));
    }

    // 9. Concatenate results into the observation vector 
    observation.segment(self_obs_len, keypoints.size()) = keypoints;
    observation.segment(self_obs_len + keypoints.size(), rootwrist.size()) = rootwrist;
    observation.tail(mask_.size()) = mask_;
}

CustomTypes::Action StableMocapTask::getAction(const CustomTypes::RobotData &robotData){
    CustomTypes::Action robotAction = BaseTask::getAction(robotData);
    return robotAction;
}

void StableMocapTask::reset(bool mocap_quat_init) {
    // BaseTask::reset(mocap_quat_init_);
    flags_.setZero(); // reset flags
}

void StableMocapTask::changeFlags() {
    flags_.setOnes();
}
