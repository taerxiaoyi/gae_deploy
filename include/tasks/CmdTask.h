// tasks/CmdTask.h
#pragma once
#include "tasks/BaseTask.h"
#include "tasks/TaskFactory.h"


class CmdTaskCfg : public BaseTaskCfg {
public:
    CmdTaskCfg(std::shared_ptr<const BaseRobotConfig> cfg)
    :BaseTaskCfg(cfg, "CmdTaskCfg")
    {   
        const auto& cmd_init_vec   = task_node_["cmd_init"].as<std::vector<float>>();
        const auto& max_cmd_vec    = task_node_["max_cmd"].as<std::vector<float>>();
        const auto& min_cmd_vec    = task_node_["min_cmd"].as<std::vector<float>>();
        const auto& cmd_scale_vec  = task_node_["obs_scale_cmd"].as<std::vector<float>>();
        cmd_init_                  = Eigen::Map<const Eigen::Vector3f>(cmd_init_vec.data());
        max_cmd_                   = Eigen::Map<const Eigen::Vector3f>(max_cmd_vec.data());
        min_cmd_                   = Eigen::Map<const Eigen::Vector3f>(min_cmd_vec.data());
        obs_scale_cmd_             = Eigen::Map<const Eigen::Vector3f>(cmd_scale_vec.data());
        DBG_INFO("[CmdTaskCfg.Const] cmd_init: "<< cmd_init_.transpose());
        DBG_INFO("[CmdTaskCfg.Const] max_cmd: "<< max_cmd_.transpose());
        DBG_INFO("[CmdTaskCfg.Const] min_cmd: "<< min_cmd_.transpose());
        DBG_INFO("[CmdTaskCfg.Const] obs_scale_cmd: "<< obs_scale_cmd_.transpose());
    }

    Eigen::Vector3f cmd_init_, max_cmd_, min_cmd_, obs_scale_cmd_;
};

class CmdTask : public BaseTask {
public:
    CmdTask(std::shared_ptr<const BaseRobotConfig> cfg,
            const std::string& device,
            const std::string& hands_type,
            const std::string& inference_engine_type,
            const std::string& precision,
            std::shared_ptr<DataBuffer<CustomTypes::MujocoStateCmd>> mujocoStateCMDBufferPtr
        );
    void resolveKeyboardInput(char key, CustomTypes::RobotData &robotData) override;    
    void resolveGamepadInput(const CommonGamepad& gamepad, CustomTypes::RobotData &robotData) override;

    void resolveSelfObservation(const CustomTypes::RobotData& robotData) override;
    void resolveTaskObservation(const CustomTypes::RobotData& robotData) override;
    void reset(bool mocap_quat_init = false) override;
    
private:
    const CmdTaskCfg *cmd_cfg_;
    std::mutex cmd_states_lock_;
    Eigen::Vector3f cmd_states_; 
};

// Register Task
namespace {
bool registered = []() {
    TaskFactory::registerTask("CmdTask", 
        [](std::shared_ptr<const BaseRobotConfig> cfg, 
           const std::string& device,
           const std::string& hands_type,
           const std::string& inference_engine_type,
           const std::string& precision,
           std::shared_ptr<DataBuffer<CustomTypes::MujocoStateCmd>> mujocoStateCMDBufferPtr) {
            return std::make_shared<CmdTask>(cfg, device, hands_type, inference_engine_type, precision, mujocoStateCMDBufferPtr);
        });
    return true;
}();
}