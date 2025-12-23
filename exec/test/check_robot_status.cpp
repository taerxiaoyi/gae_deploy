#include <thread>
#include <random>
#include <stdexcept>
#include "utility/cli.h"
#include "utility/timer.h"
#include "utility/cxxopts.hpp"
#include "sim2/base_env_attribute.h"
#include "sim2/simulator/base_mujoco.h"
#include "sim2/real/robot_backend/robot_backend_registry.h"

class MinimalMujocoViewer : public BaseMujoco, public BaseEnvAttribute{
public:
    MinimalMujocoViewer(std::shared_ptr<BaseRobotConfig> cfg,
                        const std::string& net,
                        const std::string& hands_type)
        : BaseMujoco(),
          BaseEnvAttribute(cfg, hands_type),
          net_interface_(net)
    {   
        initWorld();
        initState();
        robot_backend_->waitForLowState();
    }

    void launchViewer(){
        BaseMujoco::launchViewer("Mujoco: check robot status");
    }

    void initWorld() {
        const std::string& xml_path = (hands_type_ == "dex3") ? cfg_->xml_with_hand_path : cfg_->xml_path;
        BaseMujoco::loadXMLFile(xml_path);
        BaseMujoco::setSimulationTimestep(simulation_dt_);
        
        BaseMujoco::disableConstraints();
        BaseMujoco::disableContacts();
        BaseMujoco::setZeroGravity();

        BaseEnvAttribute::computeModelDimensions();
        BaseEnvAttribute::loadHandsConfig();
        BaseEnvAttribute::printConfingInfo();

        robot_backend_raw_state_ = CustomTypes::RobotBackendRawState(jointDim_);
        robot_backend_action_    = CustomTypes::RobotBackendAction(jointDim_, handsDim_);
        robot_backend_           = RobotBackendRegistry::instance().create(robotName_, cfg_, net_interface_, hands_type_);
        robot_backend_->initHgLowstateChannels();
    }
    
    void initState() {
        BaseEnvAttribute::setZeroState();
        BaseEnvAttribute::setPDGain();
    }

    void integrate() {
        if(!robot_backend_->getRawState(robot_backend_raw_state_)) return;

        Eigen::Vector3f rootPos = Eigen::Vector3f::Zero();  // currently set 0
        Eigen::Vector3f rootVel = Eigen::Vector3f::Zero();  // currently set 0
        rootPos[2] = 1.2;

        // Insert Root Pose 
        gc_.segment(0, 3) = rootPos;
        gc_.segment(3, 4) = robot_backend_raw_state_.root_quat;
        // Insert Root Velocity 
        gv_.segment(0, 3) = rootVel;
        gv_.segment(3, 3) = robot_backend_raw_state_.root_ang_vel;

        // Hands State (TODO)
        Eigen::VectorXf handsJointPos = Eigen::VectorXf::Zero(handsDim_);
        Eigen::VectorXf handsJointVel = Eigen::VectorXf::Zero(handsDim_);

        // construct full_position and full_velocity（joint + hands）
        Eigen::VectorXf full_position = tools::concatJointAndHand(robot_backend_raw_state_.joint_pos, handsJointPos, jointDim_, handsDim_);
        Eigen::VectorXf full_velocity = tools::concatJointAndHand(robot_backend_raw_state_.joint_vel, handsJointVel, jointDim_, handsDim_);

        if (handsDim_ > 0) { // reorder hands position
            gc_.tail(actuatorDim_) = tools::resolveCompatibilityConcat(full_position, cfg_->hand_map.at(hands_type_).joint_concat_index);
            gv_.tail(actuatorDim_) = tools::resolveCompatibilityConcat(full_velocity, cfg_->hand_map.at(hands_type_).joint_concat_index);
        } else {
            gc_.tail(actuatorDim_) = full_position;
            gv_.tail(actuatorDim_) = full_velocity;
        }
        for (int i = 0; i < mj_model_->nq; ++i) {
            mj_data_->qpos[i] = static_cast<double>(gc_[i]);
        }
        for (int i = 0; i < mj_model_->nv; ++i) {
            mj_data_->qvel[i] = static_cast<double>(gv_[i]);
        }
        stepSimulation(1);
    }

    void renderLoop() {
        Timer renderTimer(control_dt_);
        while (BaseMujoco::isViewerRunning()) {
            integrate();
            BaseMujoco::renderFrame();
            renderTimer.wait();
        }
    }

private:
    std::string net_interface_;
    std::unique_ptr<BaseRobotBackend> robot_backend_;
    CustomTypes::RobotBackendRawState robot_backend_raw_state_;
    CustomTypes::RobotBackendAction   robot_backend_action_;
};

int main(int argc, char** argv) {
    std::string exec_name = std::filesystem::path(argv[0]).filename().string();
  
    struct ProgramOptions {
        std::string config_name;
        std::string net;
        std::string hands_type;
        std::string topic_name;
        bool headless;
    };
    ProgramOptions opts;

    try {
        cxxopts::Options options(exec_name, "Check robot input and visualize using Mujoco viewer");
        options.add_options()
            ("c,config", "Config name (e.g., g1_eman)", cxxopts::value<std::string>())
            ("n,net", "Network interface name", cxxopts::value<std::string>()->default_value("eth0"))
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
        opts.net = result["net"].as<std::string>();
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
    
        MinimalMujocoViewer viewer(config, opts.net, opts.hands_type);
        viewer.launchViewer();
        viewer.renderLoop();
    } catch (const std::exception& e) {
        FRC_ERROR("[Main] Failed to construct MinimalMujocoViewer: " << e.what());
        return 1;
    }
    return 0;
}
