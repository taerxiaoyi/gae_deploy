// tasks/BaseTask.h
#pragma once

#include <cmath>
#include <mutex>
#include <string>
#include <fstream>
#include <Eigen/Core>
#include <unordered_map>
#include "types/cpp_types.h"
#include "utility/tools.h"
#include "hardware/listener.h"
#include "types/CustomTypes.h"
#include "config/BaseRobotConfig.h" 
#include "tasks/utils/mocap/MocapUEMsg.h"
#include "inference_engine/BasePolicyInferenceEngine.h"
#include "inference_engine/PolicyInferenceEngineFactory.h"
#ifdef USE_WEBCTRL
#include "client/msg/WebCmdsMsg.h"
#endif

#include "utility/data_buffer.h"

#include <nlohmann/json.hpp>
#include <fstream>


using json = nlohmann::json;

#include <array>
#include <deque>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <atomic>
#include <fstream>
#include <filesystem>
#include <cmath>

// #include "inference_engine/BasePolicyInferenceEngine.h"

class BasePolicyInferenceEngine;

class BaseTaskCfg {
public:
    BaseTaskCfg(std::shared_ptr<const BaseRobotConfig> cfg, const std::string& task_name)
    :base_task_node_(cfg->getTaskNode("BaseTaskCfg")),
     task_node_(cfg->getTaskNode(task_name))
    {   
        // base task config override
        // ---------- action_clip ----------
        if (task_node_["action_clip"]) {
            action_clip_ = task_node_["action_clip"].as<float>();
        } else {
            action_clip_ = base_task_node_["action_clip"].as<float>();
        }
        
        // ---------- action_scale ----------
        {
            std::vector<float> action_scale_vec;
            if (task_node_["action_scale"]) {
                action_scale_vec = task_node_["action_scale"].as<std::vector<float>>();
            } else {
                action_scale_vec = base_task_node_["action_scale"].as<std::vector<float>>();
            }
            action_scale_ = Eigen::VectorXf::Map(action_scale_vec.data(), action_scale_vec.size());
        }

        const YAML::Node& self_obs_scale_node = task_node_["self_obs_scale"] ? task_node_["self_obs_scale"] : base_task_node_["self_obs_scale"];
        for (auto it = self_obs_scale_node.begin(); it != self_obs_scale_node.end(); ++it){
            const std::string key = it->first.as<std::string>();
            const float value = it->second.as<float>();

            auto iter = self_obs_scale.find(key);
            if (iter != self_obs_scale.end()) {
                iter->second = value;
            } else {
                FRC_WARN("[BaseTaskCfg.Const] Unknown self_obs_scale key: " << key);
            }
        }

        for (const auto& [key, value] : self_obs_scale) {
            DBG_INFO("[BaseTaskCfg.Const] self_obs_scale_" << key.c_str() << ": " << value);
        }

        // common cfg for all task
        policy_path_   = task_node_["policy_path"]   ? getPath(task_node_["policy_path"].as<std::string>())   : "";
        openvino_path_ = task_node_["openvino_path"] ? getPath(task_node_["openvino_path"].as<std::string>()) : "";
        engine_path_   = task_node_["engine_path"]   ? getPath(task_node_["engine_path"].as<std::string>())   : "";
        if (task_node_["num_obs"]) num_obs_ = task_node_["num_obs"].as<int>();
        if (task_node_["num_actions"]) num_actions_ = task_node_["num_actions"].as<int>();
        if (task_node_["num_output_additional"]) num_output_additional_ = task_node_["num_output_additional"].as<int>();
        if (task_node_["num_hidden"]) num_hidden_ = task_node_["num_hidden"].as<int>();

        if (!task_node_["num_obs"]) {
            FRC_ERROR("[BaseTaskCfg.Const] num_obs is required in YAML config");
            throw std::runtime_error("num_obs is required");
        }
        if (!task_node_["num_actions"]) {
            FRC_ERROR("[BaseTaskCfg.Const] num_actions is required in YAML config");
            throw std::runtime_error("num_actions is required");
        }
        if (!task_node_["num_output_additional"]) {
            FRC_ERROR("[BaseTaskCfg.Const] num_output_additional is required in YAML config");
            throw std::runtime_error("num_output_additional is required");
        }
        if (!task_node_["num_hidden"]) {
            FRC_ERROR("[BaseTaskCfg.Const] num_hidden is required in YAML config");
            throw std::runtime_error("num_hidden is required");
        }
        num_obs_               = task_node_["num_obs"].as<int>();
        num_actions_           = task_node_["num_actions"].as<int>();
        num_output_additional_ = task_node_["num_output_additional"].as<int>();
        num_hidden_            = task_node_["num_hidden"].as<int>();

        // overide kp, kd and default angles
        if(task_node_["kps"]){
            auto kp_vec = task_node_["kps"].as<std::vector<float>>();
            kP_         = Eigen::VectorXf::Map(kp_vec.data(), kp_vec.size());
        } else {
            kP_ = cfg->kP;
        }

        if(task_node_["kds"]){
            auto kd_vec = task_node_["kds"].as<std::vector<float>>();
            kD_         = Eigen::VectorXf::Map(kd_vec.data(), kd_vec.size());
        } else {
            kD_ = cfg->kD;
        }
        
        if(task_node_["default_joint_pos"]){
            auto default_angles_vec = task_node_["default_joint_pos"].as<std::vector<float>>();
            default_angles          = Eigen::VectorXf::Map(default_angles_vec.data(), default_angles_vec.size());
        } else {
            default_angles = cfg->default_angles;
        }

        // hands related
        const auto& hand_cfg = cfg->getHandsConfig(cfg->hands_type);
        hands_kP_.setZero(hand_cfg.hands_num);
        hands_kD_.setZero(hand_cfg.hands_num); 
        if(task_node_["hands_kps"]){
            auto hands_kps_vec = task_node_["hands_kps"].as<std::vector<float>>();
            hands_kP_          = Eigen::VectorXf::Map(hands_kps_vec.data(), hands_kps_vec.size());
        } else {
            hands_kP_ << hand_cfg.kp_left, hand_cfg.kp_right;
        }

        if(task_node_["hands_kds"]){
            auto hands_kds_vec = task_node_["hands_kds"].as<std::vector<float>>();
            hands_kD_          = Eigen::VectorXf::Map(hands_kds_vec.data(), hands_kds_vec.size());
        } else {
            hands_kD_ << hand_cfg.kd_left, hand_cfg.kd_right;
        }

        // robot cfg related
        robot_cfg_ = cfg->getRobotConfig(cfg->robot_name);
    }

    virtual ~BaseTaskCfg() = default;
    virtual std::string getPolicyPath() const { return policy_path_; }
    virtual std::string getOpenVINOPath() const { return openvino_path_; }
    virtual std::string getEnginePath() const { return engine_path_; }
    virtual int getNumActions() const { return num_actions_; }
    virtual int getNumObs() const { return num_obs_; }
    virtual int getNumHidden() const { return num_hidden_;}
    virtual int getNumOutputAdditional() const { return num_output_additional_; }

public:
    float action_clip_;
    Eigen::VectorXf action_scale_;
    YAML::Node base_task_node_, task_node_;
    std::string policy_path_, openvino_path_, engine_path_;
    int num_obs_, num_actions_, num_output_additional_, num_hidden_;
    Eigen::VectorXf kP_, kD_, hands_kP_, hands_kD_;
    Eigen::VectorXf default_angles;
    
    std::unordered_map<std::string, float> self_obs_scale = {
        {"projected_gravity_b", 1.0f},
        {"root_ang_vel_b", 0.25f},
        {"joint_pos", 1.0f},
        {"joint_vel", 0.05f},
        {"action", 1.0f}
    };
    RobotConfig robot_cfg_;
};

class BaseTask {
public:
     BaseTask(std::shared_ptr<const BaseRobotConfig> cfg,
              std::shared_ptr<const BaseTaskCfg> task_cfg, 
              const std::string& device,
              const std::string& inference_engine_type,
              const std::string& precision,
              std::shared_ptr<DataBuffer<CustomTypes::MujocoStateCmd>> mujocoStateCMDBufferPtr,
              bool mocap_quat_init = false);
              
    virtual ~BaseTask();
    virtual CustomTypes::Action getAction(const CustomTypes::RobotData &robotData);
    virtual CustomTypes::Action getActionWarmUp(const CustomTypes::RobotData &robotData);
    
    virtual void resolveObservation(const CustomTypes::RobotData& robotData);
    virtual void resolveKeyboardInput(char key, CustomTypes::RobotData &robotData) = 0;
    virtual void resolveGamepadInput(const CommonGamepad& gamepad, CustomTypes::RobotData &robotData) = 0;  
    virtual void reset(bool mocap_quat_init = false);
    const Eigen::VectorXf& getVisualization() const;
    void processAdditionalState(const Eigen::VectorXf& visualization);
    virtual void changeFlags() {};

    MocapUE_Msg msg_file_{};
    std::shared_ptr<DataBuffer<CustomTypes::MujocoStateCmd>> mujocoStateCMDBufferPtr_;

protected:
    virtual void resolveSelfObservation(const CustomTypes::RobotData& robotData);
    virtual void resolveTaskObservation(const CustomTypes::RobotData& robotData) = 0;

    int obDim, acDim, outputAdditionalDim, handsDim;
    bool is_warm_up_ = false;
    std::shared_ptr<const BaseRobotConfig> cfg_;
    std::shared_ptr<const BaseTaskCfg> task_cfg_;

    Eigen::VectorXf observation;
    Eigen::VectorXf action, actionPrev;
    std::shared_ptr<BasePolicyInferenceEngine> engine_;
    
    // mocap related
    Eigen::VectorXf visualization_;
    bool mocap_quat_init_ = false;




    struct InferenceSaveFrame
    {
        // msg.timestamp
        int64_t tick = -1;

        // 15 * (xyz 3 + wxyz 4) = 105
        std::array<float, 15 * 7> mocap{};

        // robot state
        std::array<float, 3> root_xyz{};
        std::array<float, 4> root_wxyz{};
        std::array<float, 3> root_ang_vel{};

        std::array<float, 29> joint_pos{};
        std::array<float, 29> joint_vel{};

        // policy action
        std::array<float, 29> action{};
    };

    enum class SavePacketType
    {
        Start,
        Frame,
        MujocoResetOn,
        MujocoResetOff
    };


    struct SavePacket
    {
        SavePacketType type = SavePacketType::Frame;

        // Start / MujocoResetOn 时使用
        int fpsRounded = 0;

        // Frame 时使用
        InferenceSaveFrame frame{};
    }; 

    std::deque<SavePacket> saveQueue_;

    std::mutex saveMutex_;
    std::condition_variable saveCv_;

    std::thread saveThread_;

    bool saveThreadRunning_ = false;


    // 保存文件是否已经创建，以及当前文件对应的 fps id
    bool saveFileStarted_ = false;
    int currentSaveFps_ = -1;

    // 是否正处于 msg.timestamp == -1 的 reset 段
    bool timestampNegativeActive_ = false;


    // 最大缓存帧数
    size_t maxSaveQueueSize_ = 2000;


    // 丢帧数量
    std::atomic<uint64_t> droppedSaveFrames_{0};


    // 后台多少帧 flush 一次
    int flushEveryNFrames_ = 50;


    void startAsyncSaver();

    void stopAsyncSaver();

    void saveWorker();

    bool loadMujocoResetCmd(
        int fpsRounded,
        CustomTypes::MujocoStateCmd &cmd);

    void saveInferenceDataAsync(
        const MocapUE_Msg &msg,
        const CustomTypes::RobotData &robotData,
        const Eigen::VectorXf &action);

};

