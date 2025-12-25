// tasks/BaseTask.h
#pragma once

#include <Eigen/Core>
#include <Eigen/Dense>
#include <string>
#include <unordered_map>
#include "types/CustomTypes.h"
#include "types/cpp_types.h"
#include "config/BaseRobotConfig.h" 
#include "hardware/listener.h"
#include "utility/logger.h"
#include "utility/tools.h"
#include "inference_engine/BasePolicyInferenceEngine.h"
#include "inference_engine/PolicyInferenceEngineFactory.h"
#ifdef USE_WEBCTRL
#include "tasks/utils/mocap/WebCmdsMsg.h"
#endif

// #include "inference_engine/BasePolicyInferenceEngine.h"

class BasePolicyInferenceEngine;

struct BaseTaskCfg {
    float action_clip = 10.0;
    float action_scale = 0.25;
    std::unordered_map<std::string, float> self_obs_scale = {
        {"heading", 0.5f},
        {"projected_gravity_b", 1.0f},
        {"root_ang_vel_b", 0.25f},
        {"joint_pos", 1.0f},
        {"joint_vel", 0.05f},
        {"action", 1.0f}
    };

    virtual ~BaseTaskCfg() = default;

    virtual std::string getPolicyPath() const = 0;
    virtual std::string getEnginePath() const = 0;
    virtual int getNumActions() const = 0;
    virtual int getNumObs() const = 0;
    virtual int getNumHidden() const = 0;
    virtual int getNumOutputAdditional() const = 0;
};

class BaseTask {
public:
     BaseTask(std::shared_ptr<const BaseRobotConfig> cfg,
              std::shared_ptr<const BaseTaskCfg> task_cfg, 
              const std::string& device,
              const std::string& hands_type,
              const std::string& inference_engine_type,
              const std::string& precision);
              
    virtual ~BaseTask() = default;
    virtual CustomTypes::Action getAction(const CustomTypes::RobotData &robotData);
    virtual CustomTypes::Action getActionWarmUp(const CustomTypes::RobotData &robotData);
    
    virtual void resolveObservation(const CustomTypes::RobotData& robotData);
    virtual void resolveKeyboardInput(char key, CustomTypes::RobotData &robotData) = 0;
    virtual void resolveGamepadInput(const CommonGamepad& gamepad, CustomTypes::RobotData &robotData) = 0;
#ifdef USE_WEBCTRL
    virtual void resolveWebCommandInput(const WR_GAE_WebCmds_Msg& web_command, CustomTypes::RobotData &robotData) = 0;
#endif    
    virtual void reset();
    const Eigen::VectorXf& getVisualization() const;
    void processAdditionalState(const Eigen::VectorXf& visualization);
    
protected:
    virtual void resolveSelfObservation(const CustomTypes::RobotData& robotData);
    virtual void resolveTaskObservation(const CustomTypes::RobotData& robotData) = 0;

    int obDim, acDim, outputAdditionalDim, handsDim;
    int is_warm_up = 0;
    std::string hands_type_;
    std::shared_ptr<const BaseRobotConfig> cfg_;
    std::shared_ptr<const BaseTaskCfg> task_cfg_;
    int counter_;
    bool start_;

    Eigen::VectorXf _kP;
    Eigen::VectorXf _kD;
    Eigen::VectorXf observation;
    Eigen::VectorXf action, actionPrev;
    std::shared_ptr<BasePolicyInferenceEngine> engine_;

    Eigen::VectorXf visualization_;
};

