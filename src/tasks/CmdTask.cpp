// tasks/CmdTask.cpp
#include "tasks/CmdTask.h"

CmdTask::CmdTask(std::shared_ptr<const BaseRobotConfig> cfg,
                 const std::string& device,
                 const std::string& hands_type,
                 const std::string& inference_engine_type,
                 const std::string& precision)
    : BaseTask(cfg, std::make_shared<CmdTaskCfg>(cfg), device, inference_engine_type, precision, false) 
{
    FRC_INFO("[CmdTask.Const] CmdTask Created!");
    cmd_cfg_ = dynamic_cast<const CmdTaskCfg*>(task_cfg_.get());
    if(!cmd_cfg_){
        FRC_ERROR("[CmdTask.Const] CmdTask requires CmdTaskCfg");
        throw std::runtime_error("CmdTask requires CmdTaskCfg");
    }
    cmd_states_ = cmd_cfg_->cmd_init_;
}

void CmdTask::resolveKeyboardInput(char key, CustomTypes::RobotData &robotData) {
    constexpr float kStep    = 0.05f;
    constexpr float kYawStep = 0.05f;
    constexpr float kThresh  = 1e-2f;

    Vec3f deltaVel{0, 0, 0};
    float deltaYaw = 0.f;

    if (key == 'w') deltaVel << kStep, 0, 0;
    if (key == 's') deltaVel << -kStep, 0, 0;
    if (key == 'a') deltaVel << 0, kStep, 0;
    if (key == 'd') deltaVel << 0, -kStep, 0;
    if (key == 'q') deltaYaw = kYawStep;
    if (key == 'e') deltaYaw = -kYawStep;

    std::lock_guard<std::mutex> lock(cmd_states_lock_);

    // update linear velocity (x,y)
    if (deltaVel.norm() > kThresh) {
        cmd_states_.head<2>() += deltaVel.head<2>();
        cmd_states_.head<2>() = cmd_states_.head<2>().cwiseMax(cmd_cfg_->min_cmd_.head<2>()).cwiseMin(cmd_cfg_->max_cmd_.head<2>());
    }

    // update yaw
    if (std::abs(deltaYaw) > kThresh) {
        float yaw = cmd_states_[2] + deltaYaw;
        yaw = std::clamp(yaw, cmd_cfg_->min_cmd_[2], cmd_cfg_->max_cmd_[2]); 
        if (std::abs(yaw) < kThresh) yaw = 0.f;
        cmd_states_[2] = yaw;
    }

    if (key == ' ') {
        cmd_states_.setZero();  // space reset
    }

    FRC_INFO("[CmdTask.resolveKeyboardInput] Cmd state = " << cmd_states_.transpose());
}

void CmdTask::resolveGamepadInput(const CommonGamepad& gamepad, CustomTypes::RobotData &robotData) {
    constexpr float kDeadZone = 0.05f;
    constexpr float kThresh = 1e-2f;
    float lx = (std::fabs(gamepad.lx) > kDeadZone) ? gamepad.lx : 0.0f;
    float ly = (std::fabs(gamepad.ly) > kDeadZone) ? gamepad.ly : 0.0f;
    float rx = (std::fabs(gamepad.rx) > kDeadZone) ? gamepad.rx : 0.0f;
    
    bool joyUsed = std::fabs(lx) > 0.0f || std::fabs(ly) > 0.0f || std::fabs(rx) > 0.0f;
    Vec3f cmdVel = Vec3f::Zero();
    if (joyUsed) {
        auto mapAxis = [](float axis, float min_cmd, float max_cmd) {
            return axis >= 0.f
                ? axis * max_cmd
                : axis * (-min_cmd);
        };

        cmdVel[0] =  mapAxis(ly, cmd_cfg_->min_cmd_[0], cmd_cfg_->max_cmd_[0]);
        cmdVel[1] = -mapAxis(lx, cmd_cfg_->min_cmd_[1], cmd_cfg_->max_cmd_[1]);
        cmdVel[2] = -mapAxis(rx, cmd_cfg_->min_cmd_[2], cmd_cfg_->max_cmd_[2]);

        // only change when over threshold
        if ((cmdVel - cmd_states_).norm() > kThresh) {
            cmd_states_ = cmdVel;
            FRC_INFO("[CmdTask.resolveGamepadInput] Cmd state = " << cmd_states_.transpose());
        }
    } else {
        if (cmd_states_.norm() > kThresh) {
            cmd_states_.setZero();
        }
    }

    // cmd set zero
    if (gamepad.cmd_reset_btn.pressed) {
        cmd_states_.setZero();  
        FRC_INFO("[CmdTask.resolveGamepadInput] Cmd state = " << cmd_states_.transpose());
    }
}

#ifdef USE_WEBCTRL
void CmdTask::resolveWebCommandInput(const WR_GAE_WebCmds_Msg& web_command, CustomTypes::RobotData &robotData) {
    if(web_command.cmds == WR_GAE_WebCmds_HOLD_POSITION){
        FRC_INFO("[CmdTask.resolveWebCommandInput] hold_position on press!");
    }
    if(web_command.cmds == WR_GAE_WebCmds_RELEASE_POSITION){
        FRC_INFO("[CmdTask.resolveWebCommandInput] hold_position on release!");
    }
}
#endif

void CmdTask::resolveSelfObservation(const CustomTypes::RobotData& raw_obs) {
    BaseTask::resolveSelfObservation(raw_obs);
}

void CmdTask::resolveTaskObservation(const CustomTypes::RobotData& raw_obs) {
    Vec3f task_obs;
    {
        std::lock_guard<std::mutex> lock(cmd_states_lock_);
        task_obs = cmd_states_.cwiseProduct(cmd_cfg_->obs_scale_cmd_);
    }
    observation.segment(6 + 3 * acDim, 3) = task_obs;
}

void CmdTask::reset(bool mocap_quat_init) {
    BaseTask::reset(mocap_quat_init_);
    std::lock_guard<std::mutex> lock(cmd_states_lock_);
    cmd_states_.setZero();
    DBG_INFO("[CmdTask.reset] Reset called. cmd_states_ set zero");
}


