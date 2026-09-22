// tasks/DanceTask.h
#pragma once
#include "tasks/BaseTask.h"
#include "tasks/TaskFactory.h"
#include "utility/MotionLoader.h"

class DanceTaskCfg : public BaseTaskCfg {
public:
    DanceTaskCfg(std::shared_ptr<const BaseRobotConfig> cfg)
    :BaseTaskCfg(cfg, "DanceTaskCfg")
    {
        motion_csv_file_  = getPath(task_node_["motion_csv"].as<std::string>());
        motion_fps_       = task_node_["motion_fps"].as<int>();
    }
    std::string motion_csv_file_;
    int motion_fps_;
};

class DanceTask : public BaseTask {
public:
    DanceTask(std::shared_ptr<const BaseRobotConfig> cfg,
              const std::string& device,
              const std::string& hands_type,
              const std::string& inference_engine_type,
              const std::string& precision,
              std::shared_ptr<DataBuffer<CustomTypes::MujocoStateCmd>> mujocoStateCMDBufferPtr
              );
    CustomTypes::Action getAction(const CustomTypes::RobotData &robotData) override;
    void resolveKeyboardInput(char key, CustomTypes::RobotData &robotData) override;
    void resolveGamepadInput(const CommonGamepad& gamepad, CustomTypes::RobotData &robotData) override;
    void resolveSelfObservation(const CustomTypes::RobotData& robotData) override;
    void resolveTaskObservation(const CustomTypes::RobotData& robotData) override;
    void reset(bool mocap_quat_init = false) override;

private:
    Eigen::VectorXf computeMotionCommand();
    Eigen::VectorXf computeMotionAnchorOriB(const CustomTypes::RobotData& raw_obs);
    Eigen::VectorXf computeBaseAngVel(const CustomTypes:: RobotData& raw_obs);
    Eigen::VectorXf computeJointPosRel(const CustomTypes::RobotData& raw_obs);
    Eigen::VectorXf computeJointVelRel(const CustomTypes::RobotData& raw_obs);
    Eigen::Quaternionf computeTorsoQuat(const CustomTypes::RobotData& raw_obs);
    Eigen::Quaternionf computeAnchorQuat();

private:
    const DanceTaskCfg* dance_cfg_;
    std::unique_ptr<utility::MotionLoader> motion_loader_;
    Eigen::Quaternionf init_quat_;
    bool init_quat_computed_, start_;        
    float step_dt_ = 0.02f;   
    float motion_time_ = 0.0f;  
    int episode_length_ = 0;
};

// Register Task
namespace {
bool registered = []() {
    TaskFactory::registerTask("DanceTask", 
        [](std::shared_ptr<const BaseRobotConfig> cfg, 
           const std::string& device,
           const std::string& hands_type,
           const std::string& inference_engine_type,
           const std::string& precision,
           std::shared_ptr<DataBuffer<CustomTypes::MujocoStateCmd>> mujocoStateCMDBufferPtr) {
            return std::make_shared<DanceTask>(cfg, device, hands_type, inference_engine_type, precision, mujocoStateCMDBufferPtr);
        });
    return true;
}();
}

