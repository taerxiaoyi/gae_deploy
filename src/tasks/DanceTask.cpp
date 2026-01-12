// tasks/DanceTask.cpp
#include "tasks/DanceTask.h"

DanceTask::DanceTask(std::shared_ptr<const BaseRobotConfig> cfg,
                       const std::string& device,
                       const std::string& hands_type,
                       const std::string& inference_engine_type,
                       const std::string& precision)
     : BaseTask(cfg, std::make_shared<DanceTaskCfg>(cfg), device, inference_engine_type, precision, false),
       motion_time_(0.0f),
       init_quat_computed_(false),
       start_(false)
{
    FRC_INFO("[DanceTask.Const] Created!");
    dance_cfg_ = dynamic_cast<const DanceTaskCfg*>(task_cfg_.get());
    if(!dance_cfg_){
        FRC_ERROR("[DanceTask.Const] DanceTask requires DanceTaskCfg");
        throw std::runtime_error("DanceTask requires DanceTaskCfg");
    }

    init_quat_ = Eigen::Quaternionf::Identity();
    motion_loader_ = std::make_unique<utility::MotionLoader>(dance_cfg_->motion_csv_file_, dance_cfg_->motion_fps_);
}

void DanceTask::resolveKeyboardInput(char key, CustomTypes::RobotData &robotData) {
    if (key == 'b') {
        start_ = true;
        episode_length_ = 0;
        motion_loader_->update(0.0f);
        init_quat_computed_ = false;
        FRC_INFO("[DanceTask] Start triggered");
    }
}

void DanceTask::resolveGamepadInput(const CommonGamepad& gamepad, CustomTypes::RobotData &robotData) {

}

#ifdef USE_WEBCTRL
void DanceTask::resolveWebCommandInput(const WR_GAE_WebCmds_Msg& web_command, CustomTypes::RobotData &robotData) {
    if(web_command.cmds == WR_GAE_WebCmds_HOLD_POSITION){
        FRC_INFO("[DanceTask.resolveWebCommandInput] hold_position on press!");
    }
    if(web_command.cmds == WR_GAE_WebCmds_RELEASE_POSITION){
        FRC_INFO("[DanceTask.resolveWebCommandInput] hold_position on release!");
    }
}
#endif

void DanceTask::resolveSelfObservation(const CustomTypes::RobotData& raw_obs) {
    auto motion_cmd = computeMotionCommand(); 
    auto anchor_ori = computeMotionAnchorOriB(raw_obs); 

    Eigen::Vector3f root_ang_vel_b = raw_obs.root_ang_vel * dance_cfg_->self_obs_scale.at("root_ang_vel_b");
    Eigen::VectorXf joint_pos      = (raw_obs.joint_pos - cfg_->default_angles) * dance_cfg_->self_obs_scale.at("joint_pos");
    Eigen::VectorXf joint_vel      = raw_obs.joint_vel * dance_cfg_->self_obs_scale.at("joint_vel");
    Eigen::VectorXf last_action    = actionPrev * dance_cfg_->self_obs_scale.at("action");
    
    observation.segment(0, 58)                  = motion_cmd;
    observation.segment(58, 6)                  = anchor_ori;
    observation.segment(64, 3)                  = root_ang_vel_b;
    observation.segment(67, acDim)              = joint_pos(cfg_->env2actor);
    observation.segment(67 + acDim, acDim)      = joint_vel(cfg_->env2actor);
    observation.segment(67 + 2*acDim, acDim)    = last_action;
}

void DanceTask::resolveTaskObservation(const CustomTypes::RobotData& raw_obs) {
    if(!init_quat_computed_) {
        auto ref_quat   = motion_loader_->root_quaternion();
        auto robot_quat = computeTorsoQuat(raw_obs);

        auto ref_yaw = utility::yawQuaternion(ref_quat).toRotationMatrix();
        auto robot_yaw = utility::yawQuaternion(robot_quat).toRotationMatrix();
        init_quat_ = robot_yaw * ref_yaw.transpose();

        init_quat_computed_ = true;
        
        FRC_INFO("[DanceTask.resolveTaskObservation] init_quat initialized:  w=" << init_quat_.w() 
                 << ", x=" << init_quat_.x() 
                 << ", y=" << init_quat_.y() 
                 << ", z=" << init_quat_.z());
    }

    float motion_time = episode_length_ * step_dt_;
    
    if(motion_time > motion_loader_->duration) {
        episode_length_ = 0;
        motion_loader_->update(0.0f);
        init_quat_computed_ = false;
        FRC_INFO("[DanceTask] Motion loop restart!");
    }

    //每秒打印进度
    static float last_log_time = -1.0f;
    if(std::floor(motion_time) > std::floor(last_log_time)) {
        FRC_INFO("[DanceTask] Progress: " << motion_time
                << "s / " << motion_loader_->duration << "s");
        last_log_time = motion_time;
    }
}

CustomTypes::Action DanceTask::getAction(const CustomTypes::RobotData &robotData){
    // === 控制步推进（唯一入口） ===
    if(start_) {
        episode_length_++;
        motion_loader_->update(episode_length_ * step_dt_);
    }

    CustomTypes::Action robotAction = BaseTask::getAction(robotData);
    return robotAction;
}

// ============================================================================
// 观测计算
// ============================================================================

Eigen::VectorXf DanceTask::computeMotionCommand(){
    Eigen::VectorXf result(58);
    
    auto joint_pos = motion_loader_->joint_pos();
    auto joint_vel = motion_loader_->joint_vel();
    result.head(29) = joint_pos(cfg_->env2actor);
    result.tail(29) = joint_vel(cfg_->env2actor);
    
    return result;
}

Eigen:: VectorXf DanceTask::computeMotionAnchorOriB(const CustomTypes::RobotData& raw_obs) {
    Eigen:: Quaternionf real_quat = computeTorsoQuat(raw_obs);
    Eigen::Quaternionf ref_quat   = computeAnchorQuat();
    
    Eigen::Quaternionf error_quat = (init_quat_ * ref_quat).conjugate() * real_quat;
    Eigen::Matrix3f rot = error_quat.toRotationMatrix().transpose();
    
    Eigen::VectorXf result(6);
    result << rot(0, 0), rot(0, 1),
              rot(1, 0), rot(1, 1),
              rot(2, 0), rot(2, 1);
    
    return result;
}

Eigen::VectorXf DanceTask::computeBaseAngVel(const CustomTypes::RobotData& raw_obs) {
    return raw_obs.root_ang_vel;
}

Eigen::VectorXf DanceTask::computeJointPosRel(const CustomTypes::RobotData& raw_obs) {
    if (raw_obs.joint_pos.size() != 29 || cfg_->default_angles.size() != 29) {
        FRC_ERROR("[computeJointPosRel] Size mismatch!  raw_obs=" << raw_obs.joint_pos.size() 
                  << ", default=" << cfg_->default_angles.size());
        std::exit(1);
    }
    
    Eigen::VectorXf result(29);
    for (int i = 0; i < 29; ++i) {
        result[i] = raw_obs.joint_pos[i] - cfg_->default_angles[i];
    }
    
    static bool first_call = true;
    if(first_call){
        first_call = false;
        FRC_INFO("\n[computeJointPosRel] First call debug:");
        for (int i = 0; i < std::min(5, 29); ++i) {
            FRC_INFO("  Joint[" << i << "]: raw=" << raw_obs.joint_pos[i] 
                     << ", default=" << cfg_->default_angles[i] 
                     << ", diff=" << result[i]);
        }
    }
    return result;
}

Eigen:: VectorXf DanceTask::computeJointVelRel(const CustomTypes::RobotData& raw_obs) {
    return raw_obs.joint_vel;
}

Eigen::Quaternionf DanceTask::computeTorsoQuat(const CustomTypes::RobotData& raw_obs) {
    Eigen::Quaternionf root_quat(
        raw_obs.root_rot[0], raw_obs.root_rot[1],
        raw_obs.root_rot[2], raw_obs.root_rot[3]
    );
    
    Eigen::Quaternionf q1(Eigen::AngleAxisf(raw_obs.joint_pos[12], Eigen::Vector3f:: UnitZ()));
    Eigen::Quaternionf q2(Eigen::AngleAxisf(raw_obs.joint_pos[13], Eigen::Vector3f::UnitX()));
    Eigen::Quaternionf q3(Eigen:: AngleAxisf(raw_obs.joint_pos[14], Eigen::Vector3f::UnitY()));
    
    return root_quat * q1 * q2 * q3;
}

Eigen::Quaternionf DanceTask::computeAnchorQuat() {
    auto root_quat = motion_loader_->root_quaternion();
    auto joint_pos = motion_loader_->joint_pos();
    
    Eigen::Quaternionf q1(Eigen::AngleAxisf(joint_pos[12], Eigen::Vector3f::UnitZ()));
    Eigen::Quaternionf q2(Eigen::AngleAxisf(joint_pos[13], Eigen::Vector3f::UnitX()));
    Eigen::Quaternionf q3(Eigen::AngleAxisf(joint_pos[14], Eigen::Vector3f::UnitY()));
    
    return root_quat * q1 * q2 * q3;
}

void DanceTask::reset(bool mocap_quat_init) {
    BaseTask::reset(mocap_quat_init_);
    episode_length_ = 0;
    init_quat_computed_ = false;
    motion_loader_->update(0.0f);
    FRC_INFO("[DanceTask] Reset called");
}


