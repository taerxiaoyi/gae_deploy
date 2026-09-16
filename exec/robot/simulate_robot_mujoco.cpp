#include <cmath>
#include <array>
#include <chrono>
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
#include "sim2/simulator/mujoco/mujoco_simulation_base.h"
#include "sim2/real/hands_backend/hands_backend_registry.h"
#include "sim2/real/robot_backend/robot_backend_registry.h"
#include "tasks/utils/mocap/Keypoints.h"
#include "custom/robot/channel/channel_subscriber.hpp"

namespace custom = alan::robot::channel;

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
        initKeypointsSubscriber();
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
        // body related
        robot_backend_raw_state_ = CustomTypes::RobotBackendRawState(jointDim_);
        robot_backend_action_    = CustomTypes::RobotBackendAction(jointDim_, handsDim_);
        robot_backend_           = RobotBackendRegistry::instance().create(cfg_);
        robot_backend_->initSimulateChannel();

        // hands related
        hands_backend_raw_state_ = CustomTypes::RobotBackendRawHandState(handsDim_);
        hands_backend_action_    = CustomTypes::RobotBackendHands(handsDim_);
        hands_backend_           = HandsBackendRegistry::instance().create(cfg_);
        hands_backend_->initSimulateChannel();
    }

    void initKeypointsSubscriber() {
        custom::ChannelFactory::Instance()->Init(cfg_->mocap_domain_id);
        keypoints_subscriber_ = std::make_unique<custom::ChannelSubscriber<mujoco_visualization_KeypointsMsg>>(
            cfg_->mujoco_keypoints_topic,
            &mujoco_visualization_KeypointsMsg_desc,
            [this](const mujoco_visualization_KeypointsMsg& msg) {
                std::lock_guard<std::mutex> lock(keypoints_lock_);
                for (int i = 0; i < 90; ++i) keypoints_[i] = msg.keypoints[i];
                last_keypoints_time_ = std::chrono::steady_clock::now();
                has_keypoints_ = true;
            }
        );
        keypoints_subscriber_->InitChannel();
        FRC_INFO("[MujocoPublisher.initKeypointsSubscriber] Topic: " << cfg_->mujoco_keypoints_topic << ", domain id: " << cfg_->mocap_domain_id);
    }

    void updateKeypointsVisualization() {
        if (!sim_) return;

        std::array<float, 90> keypoints;
        {
            std::lock_guard<std::mutex> lock(keypoints_lock_);
            if (!has_keypoints_ ||
                std::chrono::steady_clock::now() - last_keypoints_time_ > std::chrono::milliseconds(500)) {
                sim_->SetUserGeoms({});
                return;
            }
            keypoints = keypoints_;
        }

        std::vector<mjvGeom> geoms;
        geoms.reserve(30);
        const mjtNum size[3] = {0.05, 0.05, 0.05};
        const float rgba[4] = {1.0f, 0.0f, 0.0f, 1.0f};
        for (int i = 0; i < 30; ++i) {
            const int offset = i * 3;
            if (!std::isfinite(keypoints[offset]) ||
                !std::isfinite(keypoints[offset + 1]) ||
                !std::isfinite(keypoints[offset + 2])) continue;

            const mjtNum pos[3] = {
                keypoints[offset],
                keypoints[offset + 1],
                keypoints[offset + 2]
            };
            mjvGeom geom;
            mjv_initGeom(&geom, mjGEOM_SPHERE, size, pos, nullptr, rgba);
            geoms.push_back(geom);
        }
        sim_->SetUserGeoms(geoms);
    }

    void computeAndApplyActuation(){
        if(!robot_backend_->getRawAction(robot_backend_action_)) return;
        if(handsDim_ > 0) hands_backend_->getRawHandAction(hands_backend_action_);

        jointPTarget = robot_backend_action_.joint_pos;
        handsPTarget = hands_backend_action_.joint_pos;
        Eigen::VectorXf body_extended = tools::concatJointAndHand(jointPTarget, handsPTarget, jointDim_, handsDim_);
        pTarget = tools::resolveCompatibilityConcat(body_extended, joint_concat_index_);

        jointVTarget = robot_backend_action_.joint_vel;
        handsVTarget = hands_backend_action_.joint_vel;
        Eigen::VectorXf hands_extended = tools::concatJointAndHand(jointVTarget, handsVTarget, jointDim_, handsDim_);
        vTarget = tools::resolveCompatibilityConcat(hands_extended, joint_concat_index_);
        
        jointPGain = robot_backend_action_.kp;
        jointDGain = robot_backend_action_.kd;
        handsPGain = hands_backend_action_.kp;
        handsDGain = hands_backend_action_.kd;

        Eigen::VectorXf raw_kp(actuatorDim_);
        raw_kp << jointPGain, handsPGain;
        fullPGain = tools::resolveCompatibilityConcat(raw_kp, joint_concat_index_);
        Eigen::VectorXf raw_kd(actuatorDim_);

        raw_kd << jointDGain, handsDGain;
        fullDGain = tools::resolveCompatibilityConcat(raw_kd, joint_concat_index_);

        std::lock_guard<std::mutex> actionLock(action_lock_);
        Eigen::VectorXf joint_pos(actuatorDim_);
        Eigen::VectorXf joint_vel(actuatorDim_);
        for (int i = 0; i < actuatorDim_; ++i) {
            const int joint_id = mj_model_->actuator_trnid[2 * i];
            joint_pos[i] = mj_data_->qpos[mj_model_->jnt_qposadr[joint_id]];
            joint_vel[i] = mj_data_->qvel[mj_model_->jnt_dofadr[joint_id]];
        }

        tauCmd = tools::pd_control(pTarget, joint_pos, fullPGain, vTarget, joint_vel, fullDGain);
        if(robot_backend_->isPolicyAlive()) for (int i = 0; i < actuatorDim_; ++i) mj_data_->ctrl[i] = tauCmd[i];
    }

    // minic real robot motor state value and order 
    void fetchData() {
        updateKeypointsVisualization();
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
     
        Eigen::VectorXf joint_pos_full(actuatorDim_);
        Eigen::VectorXf joint_vel_full(actuatorDim_);

        for (int i = 0; i < actuatorDim_; ++i) {
            const int joint_id = mj_model_->actuator_trnid[2 * i];
            joint_pos_full[i] = mj_data_->qpos[mj_model_->jnt_qposadr[joint_id]];
            joint_vel_full[i] = mj_data_->qvel[mj_model_->jnt_dofadr[joint_id]];
        }

        auto [joint_pos, hands_joint_pos] = tools::resolveCompatibilitySplit(joint_pos_full, joint_split_index_);
        robot_backend_raw_state_.joint_pos = joint_pos;
        hands_backend_raw_state_.hand_pos  = hands_joint_pos;

        auto [joint_vel, hands_joint_vel] = tools::resolveCompatibilitySplit(joint_vel_full, joint_split_index_);
        robot_backend_raw_state_.joint_vel = joint_vel;
        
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
        hands_backend_->publishHandstate(hands_backend_raw_state_);
        ++timestamp;
    }

private:
    std::mutex action_lock_;
    std::thread run_thread_;
        
    std::unique_ptr<BaseRobotBackend> robot_backend_;
    CustomTypes::RobotBackendRawState robot_backend_raw_state_;
    CustomTypes::RobotBackendAction   robot_backend_action_;

    std::unique_ptr<BaseHandsBackend> hands_backend_;
    CustomTypes::RobotBackendRawHandState hands_backend_raw_state_;
    CustomTypes::RobotBackendHands hands_backend_action_;

    std::mutex keypoints_lock_;
    std::array<float, 90> keypoints_{};
    std::chrono::steady_clock::time_point last_keypoints_time_;
    bool has_keypoints_ = false;
    std::unique_ptr<custom::ChannelSubscriber<mujoco_visualization_KeypointsMsg>> keypoints_subscriber_;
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
          ("enable_gamepad_control", "Use a computer gamepad as the simulated robot gamepad", cxxopts::value<bool>()->default_value("false")->implicit_value("true"))
          ("gamepad_id", "SDL game controller index", cxxopts::value<int>()->default_value("0"))
          ("gamepad_deadzone", "Computer gamepad dead zone, 0.0-1.0", cxxopts::value<float>()->default_value("0.05"));
        auto result = options.parse(argc, argv);
        if(tools::handleCommonCliFlow(result, options)) return 0;
        if(!tools::getCommonOpts(opts, result)) return -1;

        enable_computer_gamepad = result["enable_gamepad_control"].as<bool>();
        gamepad_id = result["gamepad_id"].as<int>();
        gamepad_dead_zone = result["gamepad_deadzone"].as<float>();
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

