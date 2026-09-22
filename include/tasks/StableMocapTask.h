// tasks/StableMocapTask.h
#pragma once
#include "utility/json.hpp"
#include "tasks/BaseTask.h"
#include "tasks/TaskFactory.h"
#include "tasks/utils/mocap/MocapMsgSubscriber.h"
#include "tasks/utils/mocap/CollectionBodyFrame.h"
using json = nlohmann::json;

class StableMocapTaskCfg : public BaseTaskCfg {
public:
    StableMocapTaskCfg(std::shared_ptr<const BaseRobotConfig> cfg)
    :BaseTaskCfg(cfg, "StableMocapTaskCfg")
    {
        if(!task_node_["self_obs_scale_heading"]) {
            FRC_ERROR("[StableMocapTaskCfg.Const] self_obs_scale_heading is required in YAML config");
            throw std::runtime_error("self_obs_scale_heading is required in YAML config");
        }
        self_obs_scale_heading_ = task_node_["self_obs_scale_heading"].as<float>();
        std::string mocap_ue_msg_version = cfg->mocap_ue5_msg_version;
        if(mocap_ue_msg_version != "v1" && mocap_ue_msg_version != "v2") {
            FRC_ERROR("[StableMocapTaskCfg.Const] mocap_ue_msg_version must be 'v1' or 'v2'");
            throw std::runtime_error("mocap_ue_msg_version must be 'v1' or 'v2'");
        }
        mocap_ue_msg_verson_ = mocap_ue_msg_version;

        if(!task_node_["json_path"]) {
            FRC_ERROR("[StableMocapTaskCfg.Const] json_path is required in YAML config");
            throw std::runtime_error("json_path is required in YAML config");
        }
        json_path_ = getPath(task_node_["json_path"].as<std::string>());
        load_from_json(json_path_);
    }

    void load_from_json(const std::string& path) {
        std::ifstream f(path);
        if (!f.is_open()) {
            FRC_ERROR("[StableMocapTaskCfg.Const] Failed to open JSON file: " << path);
            std::exit(1);
        }

        json j;
        f >> j;
        f.close();

        // --- version ---
        if(j.contains("version")) {
            version_ = j["version"].get<int>();
            DBG_INFO("[StableMocapTaskCfg.load_from_json] version found in JSON: " << version_);
        } else {
            DBG_INFO("[StableMocapTaskCfg.load_from_json] version not found in JSON, default to 1");
            version_ = 1;
        }

        // --- load dim data from json ---
        int self_obs_T   = j["self_obs"]["shape"][0];
        int self_obs_dim = j["self_obs"]["shape"][1];
        int task_obs_T   = j["task_obs"]["shape"][0];
        int task_obs_dim = j["task_obs"]["shape"][1];
        int mask_shape   = j["mask"]["shape"][0];

        // --- fixed params ---
        int root_rot  = 4;
        int keypoints = robot_cfg_.body_size * 3;
        int rootwrist = 12;
        int rootankle = 0;

        // --- calc ---
        num_obs_    = num_flags + self_obs_dim + root_rot + keypoints + rootwrist + rootankle + mask_shape;
        num_hidden_ = 21 + 25 * keypoints + 25 * rootwrist + 25 * rootankle +
                     (self_obs_T - 1) * self_obs_dim +
                     (task_obs_T - 1) * task_obs_dim;
    }

public:
    // model related params
    int num_flags                    = 1;
    float self_obs_scale_heading_;
    int version_                     = 1; 
    bool mocap_quat_init_            = true;
    std::string mocap_ue_msg_verson_ = "v1";
    std::string bone_version_        = "Cyborg15v1";

private:
    std::string json_path_;
};

class StableMocapTask : public BaseTask {
public:
    StableMocapTask(std::shared_ptr<const BaseRobotConfig> cfg,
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
    void reset(bool mocap_quat_init = true) override;
    void resolveMocaUECMD();
    void changeFlags() override;

private:
    void initMocapUsedMsgPublisher();
    void publishCollectionBodyFrame(const MocapUE_Msg& mocapue_msg, const CustomTypes::RobotData& robotData);

private:
    const StableMocapTaskCfg* stable_mocap_cfg_ = nullptr;
    Eigen::VectorXi track_keypoints_indices_;
    Eigen::VectorXf mask_, flags_;

    std::unique_ptr<MocapMsgSubscriber> stable_mocap_receiver_;
    Eigen::VectorXi left_wrist_ids_, right_wrist_ids_;

    std::unique_ptr<custom::ChannelPublisher<MocapUE_Msg>> mocap_used_msg_publisher_; 
    int64_t frame_id = 0;
    std::unique_ptr<custom::ChannelPublisher<CollectionBodyFrame_Msg>> collection_body_frame_publisher_; 
};

// Register Task
namespace {
bool registered = []() {
    TaskFactory::registerTask("StableMocapTask", 
        [](std::shared_ptr<const BaseRobotConfig> cfg, 
           const std::string& device,
           const std::string& hands_type,
           const std::string& inference_engine_type,
           const std::string& precision,
           std::shared_ptr<DataBuffer<CustomTypes::MujocoStateCmd>> mujocoStateCMDBufferPtr) {
            return std::make_shared<StableMocapTask>(cfg, device, hands_type, inference_engine_type, precision, mujocoStateCMDBufferPtr);
        });
    return true;
}();
}