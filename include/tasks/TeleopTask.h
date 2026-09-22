// tasks/TeleopTask.h
#pragma once
#include "tasks/BaseTask.h"
#include "tasks/TaskFactory.h"
#include "utility/json.hpp"
using json = nlohmann::json;

class TeleopTaskCfg : public BaseTaskCfg {
public:
    TeleopTaskCfg(std::shared_ptr<const BaseRobotConfig> cfg)
    :BaseTaskCfg(cfg, "TeleopTaskCfg")
    {
        if(!task_node_["self_obs_scale_heading"]) {
            FRC_ERROR("[TeleopTaskCfg.Const] self_obs_scale_heading is required in YAML config");
            throw std::runtime_error("self_obs_scale_heading is required in YAML config");
        }
        self_obs_scale_heading_ = task_node_["self_obs_scale_heading"].as<float>();
        motion_json_file_       = getPath(task_node_["motion_json_file"].as<std::string>());
        num_motions_            = task_node_["num_obs"].as<int>();
        num_samples_            = task_node_["num_samples"].as<int>();
        sample_timestep_inv_    = task_node_["sample_timestep_inv"].as<float>();
    }
    std::string motion_json_file_;
    int num_motions_, num_samples_;
    float sample_timestep_inv_;
    float self_obs_scale_heading_;

    std::vector<std::string> track_keypoints_names = {
        "pelvis",
        "left_knee_link", "left_ankle_roll_link", "right_knee_link", "right_ankle_roll_link",
        "left_shoulder_roll_link", "left_elbow_link","left_wrist_yaw_link", "right_shoulder_roll_link", "right_elbow_link","right_wrist_yaw_link",
    };

    std::vector<std::string> BODY_NAMES = {
        "pelvis",
        "left_hip_pitch_link","right_hip_pitch_link","waist_yaw_link",
        "left_hip_roll_link", "right_hip_roll_link", "waist_roll_link",
        "left_hip_yaw_link", "right_hip_yaw_link", "torso_link",
        "left_knee_link", "right_knee_link", "left_shoulder_pitch_link", "right_shoulder_pitch_link",
        "left_ankle_pitch_link", "right_ankle_pitch_link", "left_shoulder_roll_link", "right_shoulder_roll_link",
        "left_ankle_roll_link", "right_ankle_roll_link", "left_shoulder_yaw_link", "right_shoulder_yaw_link",
        "left_elbow_link", "right_elbow_link",
        "left_wrist_roll_link", "right_wrist_roll_link",
        "left_wrist_pitch_link", "right_wrist_pitch_link",
        "left_wrist_yaw_link", "right_wrist_yaw_link"
    };
};

class TeleopTask : public BaseTask {
public:
    TeleopTask(std::shared_ptr<const BaseRobotConfig> cfg,
               const std::string& device,
               const std::string& hands_type,
               const std::string& inference_engine_type,
               const std::string& precision,
               std::shared_ptr<DataBuffer<CustomTypes::MujocoStateCmd>> mujocoStateCMDBufferPtr);
    CustomTypes::Action getAction(const CustomTypes::RobotData &robotData) override;
    void resolveKeyboardInput(char key, CustomTypes::RobotData &robotData) override;
    void resolveGamepadInput(const CommonGamepad& gamepad, CustomTypes::RobotData &robotData) override;
    
    void resolveSelfObservation(const CustomTypes::RobotData& robotData) override;
    void resolveTaskObservation(const CustomTypes::RobotData& robotData) override;
    void loadMotion();
    void reset(bool mocap_quat_init = true) override;
    
private:
    const TeleopTaskCfg* teleop_cfg_;
    Eigen::VectorXi track_keypoints_indices_;
    Eigen::VectorXf mask_;
    int motion_id_, counter_, count_offset_;
    bool start_;
    Eigen::VectorXi motion_lib_cache_len_;
    json motion_lib_cache_;
};

// Register Task
namespace {
bool registered = []() {
    TaskFactory::registerTask("TeleopTask", 
        [](std::shared_ptr<const BaseRobotConfig> cfg, 
           const std::string& device,
           const std::string& hands_type,
           const std::string& inference_engine_type,
           const std::string& precision,
           std::shared_ptr<DataBuffer<CustomTypes::MujocoStateCmd>> mujocoStateCMDBufferPtr) {
            return std::make_shared<TeleopTask>(cfg, device, hands_type, inference_engine_type, precision, mujocoStateCMDBufferPtr);
        });
    return true;
}();
}

