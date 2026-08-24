#include <memory>
#include <csignal>
#include "utility/cli.h"
#include "utility/timer.h"
#include "utility/logger.h"
#include "utility/cxxopts.hpp"
#ifdef USE_SDL_GAMEPAD
#include "hardware/gampad/computer_gamepad.h"
#endif
#include "sim2/base_env_attribute.h"
#include "sim2/simulator/base_mujoco.h"
#include "sim2/real/robot_backend/robot_backend_registry.h"
#include "sim2/simulator/mujoco/mujoco_simulation_base.h"

class MujocoPublisher: public MujocoSimulationBase, public BaseEnvAttribute{
public:
    MujocoPublisher(std::shared_ptr<BaseRobotConfig> cfg,
                    bool enable_computer_gamepad,
                    int gamepad_id,
                    float gamepad_dead_zone)
        : MujocoSimulationBase(cfg->getXMLPath(cfg->hands_type)),
          BaseEnvAttribute(cfg)
    {
        initWorld();
        initPublisher();
#ifdef USE_SDL_GAMEPAD
        if (enable_computer_gamepad) {
            computer_gamepad_ = std::make_unique<ComputerGamepad>(gamepad_id, gamepad_dead_zone, cfg_->gamepad_type);
            if (!computer_gamepad_->start()) computer_gamepad_.reset();
        }
#else
        if (enable_computer_gamepad) {
            FRC_WARN("[MujocoPublisher.Const] Computer gamepad support requires SDL2 when building simulate_robot_mujoco");
        }
#endif
    }

    void initWorld() {
        const std::string& xml_path = cfg_->getXMLPath(hands_type_);
        BaseEnvAttribute::initAttribute();
    }

    void initPublisher() {
        robot_backend_raw_state_ = CustomTypes::RobotBackendRawState(jointDim_);
        robot_backend_action_    = CustomTypes::RobotBackendAction(jointDim_, handsDim_);
        robot_backend_           = RobotBackendRegistry::instance().create(cfg_, "eth0");
        robot_backend_->initSimulateChannel();
    }

    void computeAndApplyActuation(){
        if(!robot_backend_->getRawAction(robot_backend_action_)) return;
        // FRC_INFO(robot_backend_action_.kd.transpose());

        pTarget     = robot_backend_action_.joint_pos;
        vTarget     = robot_backend_action_.joint_vel;
        jointPGain  = robot_backend_action_.kp;
        jointDGain  = robot_backend_action_.kd;

        std::lock_guard<std::mutex> actionLock(action_lock_);
        Eigen::VectorXf joint_pos = Eigen::Map<Eigen::VectorXd>(mj_data_->qpos + 7, actuatorDim_).cast<float>();
        Eigen::VectorXf joint_vel = Eigen::Map<Eigen::VectorXd>(mj_data_->qvel + 6, actuatorDim_).cast<float>();
        tauCmd = tools::pd_control(pTarget, joint_pos, jointPGain, vTarget, joint_vel, jointDGain);
        if(robot_backend_->isPolicyAlive()) for (int i = 0; i < actuatorDim_; ++i) mj_data_->ctrl[i] = tauCmd[i];
    }

    // minic real robot motor state value and order 
    void fetchData() {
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
        robot_backend_raw_state_.root_lin_acc =
            Eigen::Vector3f(
                mj_data_->qacc[3],
                mj_data_->qacc[4],
                mj_data_->qacc[5]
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

        static int64_t timestamp = 1;
        robot_backend_raw_state_.tick = timestamp;
#ifdef USE_SDL_GAMEPAD
        if (computer_gamepad_) {
            if (!computer_gamepad_->isConnected()) {
                robot_backend_raw_state_.wireless_remote.fill(0);
            } else if (!computer_gamepad_->getWirelessRemote(robot_backend_raw_state_.wireless_remote)) {
                FRC_ERROR("[MujocoPublisher.fetchData] Unsupported gamepad type: " << cfg_->gamepad_type);
                robot_backend_raw_state_.wireless_remote.fill(0);
                computer_gamepad_.reset();
            }
        }
#endif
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
#ifdef USE_SDL_GAMEPAD
    std::unique_ptr<ComputerGamepad> computer_gamepad_;
#endif
};

std::shared_ptr<BaseRobotConfig> config = nullptr;

int main(int argc, char** argv) {
    std::string exec_name = tools::getExecFileName(argv);
    ProgramOptions opts;
    bool enable_computer_gamepad = false;
    int gamepad_id = 0;
    float gamepad_dead_zone = 0.05f;

    try {
        cxxopts::Options options(exec_name, "Simulate robot to publish lowstate and proceed torque");
        tools::addCommonRobotOptions(options);
        options.add_options("simulator")
          ("gamepad-control", "Use a computer gamepad as the simulated robot gamepad", cxxopts::value<bool>()->default_value("false")->implicit_value("true"))
          ("gamepad-id", "SDL game controller index", cxxopts::value<int>()->default_value("0"))
          ("gamepad-deadzone", "Computer gamepad dead zone, 0.0-1.0", cxxopts::value<float>()->default_value("0.05"));
        auto result = options.parse(argc, argv);
        if(tools::handleCommonCliFlow(result, options)) return 0;
        if(!tools::getCommonOpts(opts, result)) return -1;

        enable_computer_gamepad = result["gamepad-control"].as<bool>();
        gamepad_id = result["gamepad-id"].as<int>();
        gamepad_dead_zone = result["gamepad-deadzone"].as<float>();
        if (gamepad_id < 0) {
            FRC_ERROR("[Main] gamepad-id must be greater than or equal to 0");
            return -1;
        }
        if (gamepad_dead_zone < 0.0f || gamepad_dead_zone >= 1.0f) {
            FRC_ERROR("[Main] gamepad-deadzone must be in range 0.0-1.0");
            return -1;
        }
    } catch (const std::exception& e) {
        FRC_ERROR("[Main] [Argument Parsing Error] " << e.what());
        return 1;
    }

    try {
        config = tools::loadConfig(opts.config_name);
        tools::adjustConfigByOpts(config, opts);

        MujocoPublisher publisher(config,
                                  enable_computer_gamepad,
                                  gamepad_id,
                                  gamepad_dead_zone);
        publisher.run();
    } catch (const std::exception& e) {
        FRC_ERROR("Exception: " << e.what());
        return 1;
    }
    return 0;
}

