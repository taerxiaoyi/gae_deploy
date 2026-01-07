// tasks/CmdTask.cpp
#include "tasks/CmdTask.h"

CmdTask::CmdTask(std::shared_ptr<const BaseRobotConfig> cfg,
                 const std::string& device,
                 const std::string& hands_type,
                 const std::string& inference_engine_type,
                 const std::string& precision)
    : BaseTask(cfg, std::make_shared<CmdTaskCfg>(cfg), device, hands_type, inference_engine_type, precision) 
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
    constexpr float kStep = 0.05f;
    constexpr float kYawStep = 0.05f;
    constexpr float kThresh = 1e-2f;

    Vec3f deltaVel{0, 0, 0};
    float deltaYaw = 0.f;

    if (key == 'w') deltaVel << kStep, 0, 0;
    if (key == 's') deltaVel << -kStep, 0, 0;
    if (key == 'a') deltaVel << 0, kStep, 0;
    if (key == 'd') deltaVel << 0, -kStep, 0;
    if (key == 'q') deltaYaw = kYawStep;
    if (key == 'e') deltaYaw = -kYawStep;

    std::lock_guard<std::mutex> lock(cmd_states_lock_);

    // 更新线速度
    if (deltaVel.norm() > kThresh) {
        cmd_states_.head<2>() += deltaVel.head<2>();
        cmd_states_.head<2>() = cmd_states_.head<2>().cwiseMax(-cmd_cfg_->max_cmd_.head<2>()).cwiseMin(cmd_cfg_->max_cmd_.head<2>());
    }

    // 更新 yaw
    if (std::abs(deltaYaw) > kThresh) {
        float yaw = cmd_states_[2] + deltaYaw;
        yaw = std::clamp(yaw, -1.0f, 1.0f);  // 限制 yaw 范围
        if (std::abs(yaw) < kThresh) yaw = 0.f;
        cmd_states_[2] = yaw;
    }

    if (key == ' ') {
        cmd_states_.setZero();  // 空格重置
    }

    FRC_INFO("[CmdTask.resolveKeyboardInput] Cmd state = " << cmd_states_.transpose());
}

void CmdTask::resolveGamepadInput(const CommonGamepad& gamepad, CustomTypes::RobotData &robotData) {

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

void CmdTask::reset() {
    BaseTask::reset();
    std::lock_guard<std::mutex> lock(cmd_states_lock_);
    cmd_states_.setZero();
    FRC_INFO("[CmdTask.reset] Reset called. cmd_states_ set zero");
}

