// tasks/MocapTask.h
#pragma once
#include "utility/json.hpp"
#include "tasks/BaseTask.h"
#include "tasks/TaskFactory.h"
#include "tasks/utils/mocap/MocapMsgSubscriber.h"
using json = nlohmann::json;

class MocapTaskCfg : public BaseTaskCfg {
public:
    MocapTaskCfg(std::shared_ptr<const BaseRobotConfig> cfg)
    :BaseTaskCfg(cfg, "MocapTaskCfg"),
     BODY_NAMES(cfg->body_names),
     track_keypoints_names(cfg->track_keypoints_names),
     left_wrist_names_(cfg->left_wrist_names),
     right_wrist_names_(cfg->right_wrist_names),
     dst_idx(cfg->dst_idx.cast<int>()),
     src_idx(cfg->src_idx.cast<int>())
    {
        if(!task_node_["self_obs_scale_heading"]) {
            FRC_ERROR("[MocapTaskCfg.Const] self_obs_scale_heading is required in YAML config");
            throw std::runtime_error("self_obs_scale_heading is required in YAML config");
        }
        self_obs_scale_heading_ = task_node_["self_obs_scale_heading"].as<float>();
        if(!task_node_["json_path"]) {
            FRC_ERROR("[MocapTaskCfg.Const] json_path is required in YAML config");
            throw std::runtime_error("json_path is required in YAML config");
        }
        json_path_ = getPath(task_node_["json_path"].as<std::string>());
        load_from_json(json_path_);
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
        body_size = BODY_NAMES.size();
        int root_rot  = 0;
        int keypoints = body_size * 3;
        int rootwrist = 12;
        int rootankle = 12;
        
        // --- version ---
        if(j.contains("version")) {
            version_ = j["version"].get<int>();
            DBG_INFO("[MocapTaskCfg.load_from_json] version found in JSON: " << version_);
        } else {
            DBG_INFO("[MocapTaskCfg.load_from_json] version not found in JSON, default to 1");
            version_ = 1;
        }

        // --- calc ---
        if(version_ == 1){
            num_obs_    = num_flags + self_obs_dim + root_rot + keypoints + rootwrist + rootankle + mask_shape;
            num_hidden_ = 21 + 25 * keypoints + 25 * rootwrist + 25 * rootankle +
                        (self_obs_T - 1) * self_obs_dim +
                        (task_obs_T - 1) * task_obs_dim;
        } else if(version_ == 2){
            keypoints   = 11 * 7;
            num_obs_    = num_flags + self_obs_dim + root_rot + keypoints;
            num_hidden_ = 21 + 25 * keypoints +
                          self_obs_T * self_obs_dim +
                          task_obs_T * task_obs_dim;
        } else {
            FRC_ERROR("[MocapTaskCfg.load_from_json] Unsupported version: " << version_);
            throw std::runtime_error("Unsupported version in MocapTaskCfg");
        }
    }

public:
    // model related params
    int num_flags               = 1;
    int num_samples             = 1 + 8;                                          // 1 current + 8 next
    float sample_timestep_inv   = 30.0f;
    float self_obs_scale_heading_;
    int version_                = 1;                                               

    size_t body_size;
    std::vector<std::string> BODY_NAMES, track_keypoints_names;
    std::vector<std::string> left_wrist_names_, right_wrist_names_;
    Eigen::VectorXi dst_idx, src_idx;
private:
    std::string json_path_;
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
#ifdef USE_WEBCTRL    
    void resolveWebCommandInput(const WR_GAE_WebCmds_Msg& web_command, CustomTypes::RobotData &robotData) override;
#endif    
    void resolveSelfObservation(const CustomTypes::RobotData& robotData) override;
    void resolveTaskObservation(const CustomTypes::RobotData& robotData) override;
    void resolveTaskObservationV1(const CustomTypes::RobotData& robotData);
    void resolveTaskObservationV2(const CustomTypes::RobotData& robotData);
    void reset(bool mocap_quat_init = true) override;
    CustomTypes::Action getHandsAction(CustomTypes::Action& robotAction);
    void resolveMocaUECMD();

private:
    const MocapTaskCfg* mocap_cfg_ = nullptr;
    Eigen::VectorXi track_keypoints_indices_;
    Eigen::VectorXf mask_, flags_;

    std::unique_ptr<MocapMsgSubscriber> mocap_receiver_;
    Eigen::VectorXi left_wrist_ids_, right_wrist_ids_;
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