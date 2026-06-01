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
                        bool headless,
                        const std::string& net)
        : BaseMujoco(),
          BaseEnvAttribute(cfg),
          net_interface_(net)
    {   
        headless_ = headless;
        initWorld();
        robot_backend_->waitForLowState();
    }

    void launchViewer(){
        BaseMujoco::launchViewer("Mujoco: check robot status");
    }

    void initWorld() {
        BaseMujoco::loadXMLFile(cfg_->getXMLPath(hands_type_));
        BaseMujoco::setSimulationTimestep(simulation_dt_);
        
        BaseMujoco::disableConstraints();
        BaseMujoco::disableContacts();
        BaseMujoco::setZeroGravity();

        BaseEnvAttribute::initAttribute();

        listener_ = std::make_shared<Listener>(cfg_);

        robot_backend_raw_state_ = CustomTypes::RobotBackendRawState(jointDim_);
        robot_backend_action_    = CustomTypes::RobotBackendAction(jointDim_, handsDim_);
        robot_backend_           = RobotBackendRegistry::instance().create(cfg_, net_interface_);
        robot_backend_->initHgLowstateChannels();
        robot_backend_->setUserInputPtr(listener_);
    }
    
    void integrate() {
        if(!robot_backend_->getRawState(robot_backend_raw_state_)) return;

        Eigen::Vector3f root_pos = Eigen::Vector3f::Zero();  // currently set 0
        root_pos[2] = 1.2;

        // Insert Root Pose 
        gc_.segment(0, 3) = root_pos;
        gc_.segment(3, 4) = robot_backend_raw_state_.root_quat;
        // Insert Root Velocity 
        gv_.segment(0, 3) = robot_backend_raw_state_.root_lin_vel;
        gv_.segment(3, 3) = robot_backend_raw_state_.root_ang_vel;

        // Hands State (TODO)
        Eigen::VectorXf handsJointPos = Eigen::VectorXf::Zero(handsDim_);
        Eigen::VectorXf handsJointVel = Eigen::VectorXf::Zero(handsDim_);

        // construct full_position and full_velocity（joint + hands）
        Eigen::VectorXf full_position = tools::concatJointAndHand(robot_backend_raw_state_.joint_pos, handsJointPos, jointDim_, handsDim_);
        Eigen::VectorXf full_velocity = tools::concatJointAndHand(robot_backend_raw_state_.joint_vel, handsJointVel, jointDim_, handsDim_);

        if (handsDim_ > 0) { // reorder hands position

            gc_.tail(actuatorDim_) = tools::resolveCompatibilityConcat(full_position, joint_concat_index_);
            gv_.tail(actuatorDim_) = tools::resolveCompatibilityConcat(full_velocity, joint_concat_index_);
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

    bool isRunning() const {
        return running_ && (headless_ || BaseMujoco::isViewerRunning());
    }

    void renderLoop() {
        Timer renderTimer(control_dt_);
        int counter = 0;
        while (isRunning()) {
            integrate();
            if(counter % 5 == 0){
                robot_backend_->printRobotStatus();
                robot_backend_->printJoystickStatus();
            }
            counter++;
            BaseMujoco::renderFrame();
            renderTimer.wait();
        }
    }

private:
    bool running_ = true;
    std::string net_interface_;
    std::shared_ptr<Listener> listener_ = nullptr;
    std::unique_ptr<BaseRobotBackend> robot_backend_;
    CustomTypes::RobotBackendRawState robot_backend_raw_state_;
    CustomTypes::RobotBackendAction   robot_backend_action_;
};

int main(int argc, char** argv) {
    ProgramOptions opts;
    std::string exec_name = tools::getExecFileName(argv);

    try {
        cxxopts::Options options(exec_name, "Check robot input and visualize using Mujoco viewer");
        tools::addCommonRobotOptions(options);
        options.add_options("program")
            ("headless", "Run in headless mode (no GUI)", cxxopts::value<bool>()->default_value("false"));
            
        auto result = options.parse(argc, argv);
        if(tools::handleCommonCliFlow(result, options)) return 0;
        if(!tools::getCommonOpts(opts, result)) return -1;

        // parse arguments
        opts.headless = result["headless"].as<bool>();
    } catch (const std::exception& e) {
        FRC_ERROR("[Main] [Argument Parsing Error] " << e.what());
        return 1;
    }

    try {
        auto config = tools::loadConfig(opts.config_name);
        tools::adjustConfigByOpts(config, opts);
    
        MinimalMujocoViewer viewer(config, opts.headless, opts.net);
        viewer.launchViewer();
        viewer.renderLoop();
    } catch (const std::exception& e) {
        FRC_ERROR("[Main] Failed to construct MinimalMujocoViewer: " << e.what());
        return 1;
    }
    return 0;
}
