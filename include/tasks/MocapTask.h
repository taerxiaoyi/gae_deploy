// tasks/MocapTask.h
#pragma once
#include <fstream>
#include "tasks/BaseTask.h"
#include "tasks/TaskFactory.h"
#include "tasks/utils/mocap/MocapMsgSubscriber.h"
#include "utility/json.hpp"
#include "utility/project_path_resolver.h"

#include "tasks/utils/mocap/WebCmdsMsg.h"  
#include "custom/robot/channel/channel_publisher.hpp"
namespace custom = alan::robot::channel;

using json = nlohmann::json;

struct MocapTaskCfg : public BaseTaskCfg {
    std::string policy_path = getPath("resources/policies/g1/teleopTask.pt");
    std::string engine_path = getPath("resources/policies/g1/teleopTask.engine");
    std::string json_path   = getPath("resources/policies/g1/teleopTask.json");

    // model related params
    int num_flags               = 1;
    int num_obs                 = 0; //num_flags + 94 + 4 + 90 + 12 + 30;         // 231
    int num_hidden              = 0; //21 + 25*90 + 25*12 + 31*94 + 31*102;       // 8467 
    int num_actions             = 29;   
    int num_output_additional   = 90;
    int num_samples             = 1 + 8;                                          // 1 current + 8 next
    float sample_timestep_inv   = 30.0f;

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

    MocapTaskCfg() {
        load_from_json(json_path);
    }

    void load_from_json(const std::string& path) {
        std::ifstream f(path);
        if (!f.is_open()) {
            FRC_ERROR("[MocapTaskCfg.Const] Failed to open JSON file: " << path);
            std::exit(1);
        }

        json j;
        f >> j;
        f.close();

        // --- 从 JSON 读取维度信息 ---
        int self_obs_T   = j["self_obs"]["shape"][0];
        int self_obs_dim = j["self_obs"]["shape"][1];
        int task_obs_T   = j["task_obs"]["shape"][0];
        int task_obs_dim = j["task_obs"]["shape"][1];
        int mask_shape   = j["mask"]["shape"][0];

        // --- 固定参数 ---
        int root_rot  = 4;
        int keypoints = 90;
        int rootwrist = 12;


        // --- 计算 ---
        num_obs    = num_flags + self_obs_dim + root_rot + keypoints + rootwrist + mask_shape;
        num_hidden = 21 + 25 * keypoints + 25 * rootwrist +
                     (self_obs_T - 1) * self_obs_dim +
                     (task_obs_T - 1) * task_obs_dim;
    }

    std::string getPolicyPath() const override{
        return policy_path;
    }

    std::string getEnginePath() const override{
        return engine_path;
    }
    
    int getNumActions() const override{
        return num_actions;
    }

    int getNumObs() const override{
        return num_obs;
    }

    int getNumHidden() const override{
        return num_hidden;
    }

    int getNumOutputAdditional() const override{
        return num_output_additional;
    }
};

class MocapTask : public BaseTask {
public:
    MocapTask(std::shared_ptr<const BaseRobotConfig> cfg,
              const std::string& device,
              const std::string& hands_type,
              const std::string& inference_engine_type,
              const std::string& precision);
    CustomTypes::Action getAction(const CustomTypes::RobotData &robotData) override;
    void resolveKeyboardInput(char key, CustomTypes::RobotData &robotData) override;
    void resolveGamepadInput(const CommonGamepad& gamepad, CustomTypes::RobotData &robotData) override;
    void resolveWebCommandInput(const WR_GAE_WebCmds_Msg& web_command, CustomTypes::RobotData &robotData) override;
    void publishKeypoints(const WR_GAE_WebCmds_Type& cmds);
    
    void resolveSelfObservation(const CustomTypes::RobotData& robotData) override;
    void resolveTaskObservation(const CustomTypes::RobotData& robotData) override;
    void reset() override;
    CustomTypes::Action getHandsAction(CustomTypes::Action& robotAction);

private:
    MocapTaskCfg task_cfg_;
    Eigen::VectorXi track_keypoints_indices_;
    Eigen::VectorXf mask_;
    Eigen::VectorXf flags_;
    bool flags_initialized_;

    std::unique_ptr<MocapMsgSubscriber> mocap_receiver_;
    Eigen::VectorXi left_wrist_ids_, right_wrist_ids_;
    
    std::unique_ptr<custom::ChannelPublisher<WR_GAE_WebCmds_Msg>> cmds_response_publisher_; 
};


// Register Task
namespace {
bool registered = []() {
    TaskFactory::registerTask("MocapTask", 
        [](std::shared_ptr<const BaseRobotConfig> cfg, 
           const std::string& device,
           const std::string& hands_type,
           const std::string& inference_engine_type,
           const std::string& precision) {
            return std::make_shared<MocapTask>(cfg, device, hands_type, inference_engine_type, precision);
        });
    return true;
}();
}