// tasks/MocapTask.cpp
#include "tasks/MocapTask.h"

MocapTask::MocapTask(std::shared_ptr<const BaseRobotConfig> cfg,
                     const std::string& device,
                     const std::string& hands_type,
                     const std::string& inference_engine_type,
                     const std::string& precision)
      : BaseTask(cfg, std::make_shared<MocapTaskCfg>(), device, hands_type, inference_engine_type, precision),
        task_cfg_() 
{
    FRC_INFO("[MocapTask.Const] MocapTask Created!");
    
    // 1. 提取 track_keypoints 对应的下标索引
    const auto& body_names = task_cfg_.BODY_NAMES;
    const auto& track_names = task_cfg_.track_keypoints_names;

    std::vector<int> temp_indices;
    for (const auto& name : track_names) {
        auto it = std::find(body_names.begin(), body_names.end(), name);
        if (it != body_names.end()) {
            temp_indices.push_back(static_cast<int>(std::distance(body_names.begin(), it)));
        } else {
            throw std::runtime_error("Body name not found in BODY_NAMES: " + name);
        }
    }

    // 转换为 Eigen::VectorXi
    track_keypoints_indices_ = Eigen::Map<Eigen::VectorXi>(temp_indices.data(), static_cast<int>(temp_indices.size()));

    // 2. 创建 mask_ 向量
    int n_bodies = static_cast<int>(body_names.size());
    mask_ = Eigen::VectorXf::Zero(n_bodies);
    for (int i = 0; i < track_keypoints_indices_.size(); ++i) {
        mask_[track_keypoints_indices_[i]] = 1.0f;
    }
    FRC_INFO("[MocapTask.Const] Mask: " << mask_.transpose());

    // 3. create mocap receiver
    mocap_receiver_ = std::make_unique<MocapMsgSubscriber>(task_cfg_.sample_timestep_inv, task_cfg_.num_samples, cfg);

    // 4. used for MocapTask with hands
    std::vector<int> temp_left;
    for (const auto& name : std::vector<std::string>{
        "left_wrist_roll_link",
        "left_wrist_pitch_link",
        "left_wrist_yaw_link"
    }) {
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
    for (const auto& name : std::vector<std::string>{
        "right_wrist_roll_link",
        "right_wrist_pitch_link",
        "right_wrist_yaw_link"
    }) {
        auto it = std::find(body_names.begin(), body_names.end(), name);
        if (it != body_names.end()) {
            temp_right.push_back(static_cast<int>(std::distance(body_names.begin(), it)) - 1);
        } else {
            throw std::runtime_error("Missing body name: " + name);
        }
    }
    right_wrist_ids_ = Eigen::Map<Eigen::VectorXi>(temp_right.data(), static_cast<int>(temp_right.size()));

    // 5. initialize flags vector 
    flags_ = Eigen::VectorXf::Zero(task_cfg_.num_flags);
}

void MocapTask::resolveKeyboardInput(char key, CustomTypes::RobotData &robotData) {
    FRC_INFO("[MocapTask.resolveKeyboardInput] Key pressed: " << key);
}

void MocapTask::resolveGamepadInput(const unitree::common::Gamepad& gamepad, CustomTypes::RobotData &robotData) {
//   if(gamepad.A.on_press && !flags_initialized_){
//        // change flags value when button A first timec on press
//        FRC_HIGHLIGHT("[MocapTask.resolveGamepadInput] Gamepad A on press, So set flags to ones!");
//        flags_.setOnes();
//        flags_initialized_ = true;
//    }

    if(gamepad.X.on_press){
        FRC_HIGHLIGHT("[MocapTask.resolveGamepadInput] Gamepad X on press, set flags to zeros!");
        flags_.setZero();
    }

    if(gamepad.X.on_release){
        FRC_HIGHLIGHT("[MocapTask.resolveGamepadInput] Gamepad X on release, set flags to ones!");
        flags_.setOnes();
    }
}

void MocapTask::resolveSelfObservation(const CustomTypes::RobotData& raw_obs) {
    BaseTask::resolveSelfObservation(raw_obs);

    // 1. compute heading
    float heading = tools::getHeadingFromQuat(raw_obs.root_rot);
    float scaled_heading = heading * task_cfg_.self_obs_scale.at("heading");

    int shift_len = flags_.size() + 1; // N flags + 1 heading

    // 2. shift existing observation backwards by shift_len
    for (int i = observation.size() - 1; i >= shift_len; --i) {
        observation(i) = observation(i - shift_len);
    }

    // 3. insert flags
    for (int j = 0; j < flags_.size(); ++j) {
        observation(j) = flags_(j);
    }

    // 4. insert heading after flags
    observation(flags_.size()) = scaled_heading;

    // 5. append root_rot
    observation.segment(flags_.size() + 1 + 93, raw_obs.root_rot.size()) = raw_obs.root_rot;
}

// void MocapTask::resolveTaskObservation(const CustomTypes::RobotData& raw_obs) {
//     // 1. Length of self observation 
//     const int self_obs_len = static_cast<int>(flags_.size() + 1 + 93 + raw_obs.root_rot.size());

//     // 2. Receive mocap message from subscriber
//     auto msg = mocap_receiver_->subscribe();

//     // 3. Map raw mocap xyz data into a 15x3 Eigen matrix
//     Eigen::Map<const Eigen::Matrix<float, 15, 3, Eigen::RowMajor>> xyz(msg.xyz, 15, 3);

//     // 4. Create stickman matrix (30x3), initialized with zeros
//     Eigen::Matrix<float, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> g1_stickman =
//         Eigen::Matrix<float, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>::Zero(30, 3);

//     // 5. Copy selected rows from xyz into g1_stickman
//     std::vector<int> dst_idx = {0, 4, 6, 10, 12, 17, 19, 22, 24, 26, 29};
//     std::vector<int> src_idx = {0, 2, 3, 6, 7, 9, 10, 11, 12, 13, 14};

//     for (size_t i = 0; i < dst_idx.size(); ++i) {
//         g1_stickman.row(dst_idx[i]) = xyz.row(src_idx[i]);
//     }
    
//     // 6. Flatten g1_stickman (30x3 -> 90) into a vector
//     Eigen::VectorXf keypoints = Eigen::Map<
//         Eigen::Matrix<float, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>
//     >(
//         g1_stickman.data(), g1_stickman.rows() * g1_stickman.cols(), 1
//     );

//     // 7. Map msg.wxyz (length = 15*4) into a 15x4 matrix
//     Eigen::Map<const Eigen::Matrix<float, 15, 4, Eigen::RowMajor>> wxyz(msg.wxyz);

//     // Define index mapping (source rows in wxyz, destination rows in rootwrist_mat)
//     std::vector<int> rw_src_idx = {0, 11, 14};
//     std::vector<int> rw_dst_idx = {0, 1, 2};

//     // Collect into a 3x4 matrix
//     Eigen::Matrix<float, 3, 4, Eigen::RowMajor> rootwrist_mat;
//     for (size_t i = 0; i < rw_dst_idx.size(); ++i) {
//         rootwrist_mat.row(rw_dst_idx[i]) = wxyz.row(rw_src_idx[i]);
//     }

//     // Flatten into a 12-d vector
//     Eigen::VectorXf rootwrist = Eigen::Map<Eigen::VectorXf>(
//         rootwrist_mat.data(), rootwrist_mat.rows() * rootwrist_mat.cols(), 1
//     );

//     // 8. Dimension consistency check 
//     const int expected_len = observation.size();
//     const int actual_len = self_obs_len + keypoints.size() + rootwrist.size() + mask_.size();

//     if (expected_len != actual_len) {
//         throw std::runtime_error(
//             "[MocapTask.resolveTaskObservation] Observation dimension mismatch! "
//             "Expected=" + std::to_string(expected_len) +
//             ", Actual=" + std::to_string(actual_len) +
//             " | self_obs=" + std::to_string(self_obs_len) +
//             ", stickman=" + std::to_string(keypoints.size()) +
//             ", rootwrist=" + std::to_string(rootwrist.size()) +
//             ", mask=" + std::to_string(mask_.size()));
//     }

//     // 9. Concatenate results into the observation vector 
//     observation.segment(self_obs_len, keypoints.size()) = keypoints;
//     observation.segment(self_obs_len + keypoints.size(), rootwrist.size()) = rootwrist;
//     observation.tail(mask_.size()) = mask_;
// }

void MocapTask::resolveTaskObservation(const CustomTypes::RobotData& raw_obs) {
    // 1. Length of self observation 
    const int self_obs_len = static_cast<int>(flags_.size() + 1 + 93 + raw_obs.root_rot.size());

    // 2. Receive mocap message from subscriber
    auto msg = mocap_receiver_->subscribe();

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
    for (size_t i = 0; i < rw_dst_idx.size(); ++i) {
        rootwrist_mat.row(rw_dst_idx[i]) = wxyz.row(rw_src_idx[i]);
    }

    // Flatten into a 12-d vector
    Eigen::VectorXf rootwrist = Eigen::Map<Eigen::VectorXf>(
        rootwrist_mat.data(), rootwrist_mat.rows() * rootwrist_mat.cols(), 1
    );

    // 8. Dimension consistency check 
    const int expected_len = observation.size();
    const int actual_len = self_obs_len + keypoints.size() + rootwrist.size() + mask_.size();

    if (expected_len != actual_len) {
        throw std::runtime_error(
            "[MocapTask.resolveTaskObservation] Observation dimension mismatch! "
            "Expected=" + std::to_string(expected_len) +
            ", Actual=" + std::to_string(actual_len) +
            " | self_obs=" + std::to_string(self_obs_len) +
            ", stickman=" + std::to_string(keypoints.size()) +
            ", rootwrist=" + std::to_string(rootwrist.size()) +
            ", mask=" + std::to_string(mask_.size()));
    }

    // 9. Concatenate results into the observation vector 
    observation.segment(self_obs_len, keypoints.size()) = keypoints;
    observation.segment(self_obs_len + keypoints.size(), rootwrist.size()) = rootwrist;
    observation.tail(mask_.size()) = mask_;
}

CustomTypes::Action MocapTask::getAction(const CustomTypes::RobotData &robotData){
    CustomTypes::Action robotAction = BaseTask::getAction(robotData);
    // getHandsAction(robotAction);
    return robotAction;
}

CustomTypes::Action MocapTask::getHandsAction(CustomTypes::Action& robotAction) {
    auto hands_data = mocap_receiver_->subscribeHands();

    // if not has message or hands_type not equal to dex3, do not run hands logical
    const auto& valid_flag = hands_data.at("valid");
    if (valid_flag[0] != 1.0f || hands_type_ != "dex3") {
        // robotAction.handsPosition.setOnes();
        return robotAction;  
    }

    const auto& left_wrist = hands_data.at("left_wrist_joints");
    const auto& right_wrist = hands_data.at("right_wrist_joints");
    const auto& hands_joints = hands_data.at("hands_joints");

    // 1. 写入 wrist motorPosition
    for (int i = 0; i < left_wrist_ids_.size(); ++i) {
        int idx = left_wrist_ids_[i];
        robotAction.motorPosition[idx] = left_wrist[i] / task_cfg_.action_scale;
    }
    for (int i = 0; i < right_wrist_ids_.size(); ++i) {
        int idx = right_wrist_ids_[i];
        robotAction.motorPosition[idx] = right_wrist[i] / task_cfg_.action_scale;
    }

    // 2. hands_joints 是一个长度为 14 的 VectorXf，直接赋值
    robotAction.handsPosition = hands_joints;
    robotAction.handsVelocity.setZero();
    robotAction.handsTorque.setZero();

    return robotAction;
}

void MocapTask::reset() {
    BaseTask::reset();
}
