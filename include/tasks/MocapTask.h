// tasks/MocapTask.h
#pragma once
#include "utility/json.hpp"
#include "tasks/BaseTask.h"
#include "tasks/TaskFactory.h"
#include "tasks/utils/mocap/MocapMsgSubscriber.h"
#include "tasks/utils/mocap/CollectionBodyFrame.h"
using json = nlohmann::json;

class MocapTaskCfg : public BaseTaskCfg {
public:
    MocapTaskCfg(std::shared_ptr<const BaseRobotConfig> cfg)
    :BaseTaskCfg(cfg, "MocapTaskCfg")
    {
        if(!task_node_["self_obs_scale_heading"]) {
            FRC_ERROR("[MocapTaskCfg.Const] self_obs_scale_heading is required in YAML config");
            throw std::runtime_error("self_obs_scale_heading is required in YAML config");
        }
        self_obs_scale_heading_ = task_node_["self_obs_scale_heading"].as<float>();
        std::string mocap_ue_msg_version = cfg->mocap_ue5_msg_version;
        if(mocap_ue_msg_version != "v1" && mocap_ue_msg_version != "v2") {
            FRC_ERROR("[MocapTaskCfg.Const] mocap_ue_msg_version must be 'v1' or 'v2'");
            throw std::runtime_error("mocap_ue_msg_version must be 'v1' or 'v2'");
        }
        mocap_ue_msg_verson_ = mocap_ue_msg_version;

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

        // --- load dim data from json ---
        int self_obs_T   = j["self_obs"]["shape"][0];
        int self_obs_dim = j["self_obs"]["shape"][1];
        int task_obs_T   = j["task_obs"]["shape"][0];
        int task_obs_dim = j["task_obs"]["shape"][1];

        // --- fixed params ---
        int root_rot    = 0;
        int keypoints_T = 25;
        int keypoints   = robot_cfg_.body_size * 3;
        int rootwrist   = 12;
        int rootankle   = 12;
        
        // --- version ---
        if(j.contains("version")) {
            version_ = j["version"].get<int>();
            DBG_INFO("[MocapTaskCfg.load_from_json] version found in JSON: " << version_);
        } else {
            DBG_INFO("[MocapTaskCfg.load_from_json] version not found in JSON, default to 1");
            version_ = 1;
        }

        // --- calc ---
        if(version_ == 1) {
            int mask_shape = j["mask"]["shape"][0];
            num_obs_    = num_flags + self_obs_dim + root_rot + keypoints + rootwrist + rootankle + mask_shape;
            num_hidden_ = 21 + keypoints_T * keypoints + 25 * rootwrist + 25 * rootankle +
                        (self_obs_T - 1) * self_obs_dim +
                        (task_obs_T - 1) * task_obs_dim;
        } else if (version_ == 2) {
            keypoints   = 11 * 7;
            num_obs_    = num_flags + self_obs_dim + root_rot + keypoints;
            num_hidden_ = 21 + keypoints_T * keypoints +
                          self_obs_T * self_obs_dim +
                          task_obs_T * task_obs_dim;
        } else if (version_ == 3) {
            mocap_quat_init_     = false;
            
            lag_shift_min_ = j["lags"]["shift_range"][0].get<int>();
            lag_shift_max_ = j["lags"]["shift_range"][1].get<int>();

            keypoints   = 11 * 7;
            num_obs_    = num_flags + self_obs_dim + root_rot + keypoints;
            num_hidden_ = keypoints_T * keypoints +
                          self_obs_T * self_obs_dim +
                          task_obs_T * task_obs_dim;
        } else if (version_ == 4 || version_ == 5) {
            mocap_quat_init_     = false;
            if (mocap_ue_msg_verson_ != "v2") {
                FRC_WARN("[MocapTaskCfg.load_from_json] Policy Version 4 requires 23 mocap points; override mocap_ue_msg_version from v1 to v2");
            }
            // get keypoints from json
            if(j.contains("keypoints")) {
                keypoints_T = j["keypoints"]["shape"][0];
                keypoints   = j["keypoints"]["shape"][1];
                DBG_INFO("[MocapTaskCfg.load_from_json] keypoints found in JSON: keypints_T: " << keypoints_T << ", keypoints: " << keypoints);
            } else {
                keypoints_T = 100;
                keypoints   = 23 * 7;
                DBG_INFO("[MocapTaskCfg.load_from_json] keypoints not found in JSON, keypoints_T default to 100 and keypoints default to 23 * 7");
            }

            mocap_ue_msg_verson_ = "v2";
            bone_version_        = "Cyborg23v1";

            lag_shift_min_ = j["lags"]["shift_range"][0].get<int>();
            lag_shift_max_ = j["lags"]["shift_range"][1].get<int>();

            num_obs_    = num_flags + self_obs_dim + root_rot + keypoints;
            num_hidden_ = keypoints_T * keypoints +
                          self_obs_T * self_obs_dim +
                          task_obs_T * task_obs_dim;
        } else {
            FRC_ERROR("[MocapTaskCfg.load_from_json] Unsupported version: " << version_);
            throw std::runtime_error("Unsupported version in MocapTaskCfg");
        }
    }

public:
    // model related params
    int num_flags                    = 1;
    float self_obs_scale_heading_;
    int version_                     = 1;    
    int lag_shift_min_               = 0;
    int lag_shift_max_               = 0;
    bool mocap_quat_init_            = true;
    std::string mocap_ue_msg_verson_ = "v1";
    std::string bone_version_        = "Cyborg15v1";
    
private:
    std::string json_path_;
};

class MocapTask : public BaseTask {
public:
    MocapTask(std::shared_ptr<const BaseRobotConfig> cfg,
              const std::string& device,
              const std::string& hands_type,
              const std::string& inference_engine_type,
              const std::string& precision,
              std::shared_ptr<DataBuffer<CustomTypes::MujocoStateCmd>> mujocoStateCMDBufferPtr);
    CustomTypes::Action getAction(const CustomTypes::RobotData &robotData) override;
    void resolveKeyboardInput(char key, CustomTypes::RobotData &robotData) override;
    void resolveGamepadInput(const CommonGamepad& gamepad, CustomTypes::RobotData &robotData) override;  
    void resolveSelfObservation(const CustomTypes::RobotData& robotData) override;
    void resolveSelfObservationV5(const CustomTypes::RobotData& robotData); 
    void resolveTaskObservation(const CustomTypes::RobotData& robotData) override;
    void resolveTaskObservationV1(int self_obs_len, const MocapUE_Msg& mocap_msg);
    void resolveTaskObservationV2_3(int self_obs_len, const MocapUE_Msg& mocap_msg);
    void resolveTaskObservationV4_5(int self_obs_len, const MocapUE_MsgV2& mocap_msg);
    void reset(bool mocap_quat_init = true) override;
    void resolveMocaUECMD();
    void changeFlags() override;

private:
    void initMocapUsedMsgPublisher();
    void publishCollectionBodyFrame(const MocapUE_Msg& mocapue_msg, const CustomTypes::RobotData& robotData);
    void publishCollectionBodyFrame(const MocapUE_MsgV2& mocapue_msg, const CustomTypes::RobotData& robotData);

private:
    const MocapTaskCfg* mocap_cfg_ = nullptr;
    Eigen::VectorXi track_keypoints_indices_;
    Eigen::VectorXf mask_, flags_;
    int lag_value_ = 0; // related to version 3

    std::unique_ptr<MocapMsgSubscriber> mocap_receiver_;
    Eigen::VectorXi left_wrist_ids_, right_wrist_ids_;
    
    std::unique_ptr<custom::ChannelPublisher<MocapUE_Msg>> mocap_used_msg_publisher_; 
    int64_t frame_id = 0;
    std::unique_ptr<custom::ChannelPublisher<CollectionBodyFrame_Msg>> collection_body_frame_publisher_; 
};

// Register Task
namespace {
bool registered = []() {
    TaskFactory::registerTask("MocapTask", 
        [](std::shared_ptr<const BaseRobotConfig> cfg, 
           const std::string& device,
           const std::string& hands_type,
           const std::string& inference_engine_type,
           const std::string& precision,
           std::shared_ptr<DataBuffer<CustomTypes::MujocoStateCmd>> mujocoStateCMDBufferPtr) {
            return std::make_shared<MocapTask>(cfg, device, hands_type, inference_engine_type, precision, mujocoStateCMDBufferPtr);
        });
    return true;
}();
}