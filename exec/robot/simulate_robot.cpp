#include <memory>
#include <csignal>
#include "utility/cli.h"
#include "utility/timer.h"
#include "utility/logger.h"
#include "utility/cxxopts.hpp"
#include "sim2/base_env_attribute.h"
#include "sim2/simulator/base_mujoco.h"
#include "sim2/real/robot_backend/robot_backend_registry.h"

class MujocoPublisher: public BaseMujoco, public BaseEnvAttribute{
public:
    MujocoPublisher(std::shared_ptr<BaseRobotConfig> cfg,
                    const std::string& hands_type)
        : BaseMujoco(),
          BaseEnvAttribute(cfg, hands_type)
    {
        initWorld();
        initState();
        initPublisher();
    }

    void initWorld() {
        const std::string& xml_path = (hands_type_ == "dex3") ? cfg_->xml_with_hand_path : cfg_->xml_path;
        BaseMujoco::loadXMLFile(xml_path);
        BaseMujoco::setSimulationTimestep(simulation_dt_);
        
        BaseEnvAttribute::computeModelDimensions();
        BaseEnvAttribute::loadHandsConfig();
        BaseEnvAttribute::printConfingInfo();
    }

    void initState() {
        BaseEnvAttribute::setZeroState();
        BaseEnvAttribute::setPDGain();
    }

    void initPublisher() {
        robot_backend_raw_state_ = CustomTypes::RobotBackendRawState(jointDim_);
        robot_backend_action_    = CustomTypes::RobotBackendAction(jointDim_, handsDim_);
        robot_backend_           = RobotBackendRegistry::instance().create(robotName_, cfg_, "eth0", hands_type_);
        robot_backend_->initSimulateChannel();
    }

    void renderLoop() {
        BaseMujoco::launchViewer();
        
        RateLimiter renderTimer(1.0 / control_dt_, "mujoco render loop", false);
        while (BaseMujoco::isViewerRunning()) {
            integrate();  
            simulatePublisher();
            BaseMujoco::renderFrame();
            renderTimer.wait();
        }
    }
    
    void integrate() {
        if(!robot_backend_->getRawAction(robot_backend_action_)) return;
        // FRC_INFO(robot_backend_action_.kd.transpose());

        pTarget     = robot_backend_action_.joint_pos;
        vTarget     = robot_backend_action_.joint_vel;
        jointPGain  = robot_backend_action_.kp;
        jointDGain  = robot_backend_action_.kd;
        
        stepSimulation(int(control_dt_ / simulation_dt_));
    }

    void computeAndApplyActuation(){
        std::lock_guard<std::mutex> actionLock(action_lock_);
        Eigen::VectorXf joint_pos = Eigen::Map<Eigen::VectorXd>(mj_data_->qpos + 7, actuatorDim_).cast<float>();
        Eigen::VectorXf joint_vel = Eigen::Map<Eigen::VectorXd>(mj_data_->qvel + 6, actuatorDim_).cast<float>();
        tauCmd = tools::pd_control(pTarget, joint_pos, jointPGain, vTarget, joint_vel, jointDGain);
        for (int i = 0; i < actuatorDim_; ++i) mj_data_->ctrl[i] = tauCmd[i];
    }

    void simulatePublisher() {
        updateData();
        publishState();
    }
    
    // minic real robot motor state value and order 
    void updateData() {
        robot_backend_raw_state_.root_quat =
            Eigen::Vector4f(
                mj_data_->qpos[3],
                mj_data_->qpos[4],
                mj_data_->qpos[5],
                mj_data_->qpos[6]
            );
        robot_backend_raw_state_.root_ang_vel =
            Eigen::Vector3f(
                mj_data_->qvel[3],
                mj_data_->qvel[4],
                mj_data_->qvel[5]
            );

        robot_backend_raw_state_.joint_pos =
            Eigen::Map<const Eigen::VectorXd>(
                mj_data_->qpos + 7,
                jointDim_
            ).cast<float>();

        robot_backend_raw_state_.joint_vel =
            Eigen::Map<const Eigen::VectorXd>(
                mj_data_->qvel + 6,
                jointDim_
            ).cast<float>();
    }

    void publishState() {
        static int64_t timestamp = 1;
        robot_backend_raw_state_.tick = timestamp;
        robot_backend_->publishLowstate(robot_backend_raw_state_);
        ++timestamp;
    }

private:
    Eigen::VectorXf jointPos, jointVel;
    
    std::mutex state_lock_;
    std::mutex action_lock_;
    std::thread run_thread_;
        
    std::unique_ptr<BaseRobotBackend> robot_backend_;
    CustomTypes::RobotBackendRawState robot_backend_raw_state_;
    CustomTypes::RobotBackendAction   robot_backend_action_;
};

int main(int argc, char** argv) {
    std::string exec_name = std::filesystem::path(argv[0]).filename().string();

    struct ProgramOptions {
        std::string config_name;
        std::string hands_type;
        std::string topic_name;
        bool headless;
    };
    ProgramOptions opts;

    try {
        cxxopts::Options options(exec_name, "Simulate robot to publish lowstate and proceed torque");
        options.add_options()
            ("c,config", "Config name (e.g., g1_eman)", cxxopts::value<std::string>())
            ("hands_type", "hands_type type: box | dex3", cxxopts::value<std::string>()->default_value("box"))
            ("topic_name", "Topic prefix: mujoco | rt", cxxopts::value<std::string>()->default_value("mujoco"))
            ("v,version", "Show version information")
            ("h,help", "Print usage");

        auto result = options.parse(argc, argv);

        if (result.count("version") || result.count("v")) {
            FRC_INFO("[Main] Current Policy Deploy Version: " << POLICY_DEPLOY_VERSION_STR);
            return 0;
        }

        if (result.count("help") || !result.count("config")) {
            FRC_INFO("[Main] \n" << options.help());
            return 0;
        }

        // parse arguments
        opts.config_name = result["config"].as<std::string>();
        opts.hands_type = result["hands_type"].as<std::string>();
        opts.topic_name = result["topic_name"].as<std::string>();

        // lowercase string args
        cli::to_lower(opts.hands_type);
        cli::to_lower(opts.topic_name);

    } catch (const std::exception& e) {
        FRC_ERROR("[Main] [Argument Parsing Error] " << e.what());
        return 1;
    }

    try {
        auto config = tools::loadConfig(opts.config_name);
        // change topic name according to topic name type
        if (opts.topic_name == "rt") {
            config->lowcmd_topic   = config->unitree_lowcmd_topic;
            config->lowstate_topic = config->unitree_lowstate_topic;
        } else {
            config->lowcmd_topic   = config->mujoco_lowcmd_topic;
            config->lowstate_topic = config->mujoco_lowstate_topic;
        }
    
        MujocoPublisher publisher(config, opts.hands_type);
        publisher.renderLoop();
    } catch (const std::exception& e) {
        FRC_ERROR("Exception: " << e.what());
        return 1;
    }
    return 0;
}


