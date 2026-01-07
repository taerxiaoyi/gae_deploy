#include <stdexcept>
#include "utility/cli.h"
#include "utility/timer.h"
#include "utility/cxxopts.hpp"
#include "sim2/base_env_attribute.h"
#include "sim2/real/robot_backend/robot_backend_registry.h"

class LowstateParser: public BaseEnvAttribute
{
public:
    LowstateParser(std::shared_ptr<BaseRobotConfig> cfg,
                    const std::string& hands_type)
                    : BaseEnvAttribute(cfg, hands_type)
    {
        listener_ = std::make_shared<Listener>(cfg_);
        listener_->setGamepadType(cfg_->gamepad_type);
        robot_backend_raw_state_ = CustomTypes::RobotBackendRawState(jointDim_);
        robot_backend_action_    = CustomTypes::RobotBackendAction(jointDim_, handsDim_);
        robot_backend_           = RobotBackendRegistry::instance().create(robotName_, cfg_, "eth0", hands_type_);
        robot_backend_->initHgLowstateChannels();
        robot_backend_->setUserInputPtr(listener_);
        robot_backend_->waitForLowState();
    }

    void spin() {
        RateLimiter rate(100.0, "lowstate parser");  // 100 Hz

        while (true) {
            if (robot_backend_->getRawState(robot_backend_raw_state_)) {
                printRobotStatus();
                robot_backend_->printJoystickStatus();
            }
            rate.wait();
        }
    }


    void printRobotStatus() {
        FRC_INFO("========== Robot Status ==========");

        // Tick
        FRC_INFO("Tick: " << robot_backend_raw_state_.tick);

        // IMU quaternion
        FRC_INFO("IMU Quaternion: ["
                << robot_backend_raw_state_.root_quat[0] << ", "
                << robot_backend_raw_state_.root_quat[1] << ", "
                << robot_backend_raw_state_.root_quat[2] << ", "
                << robot_backend_raw_state_.root_quat[3] << "]");

        // IMU gyro
        FRC_INFO("IMU Gyro: ["
                << robot_backend_raw_state_.root_ang_vel[0] << ", "
                << robot_backend_raw_state_.root_ang_vel[1] << ", "
                << robot_backend_raw_state_.root_ang_vel[2] << "]");

        // Joint pos
        {
            std::ostringstream oss;
            oss << "Joint Pos: ";
            for (int i = 0; i < jointDim_; ++i) oss << robot_backend_raw_state_.joint_pos[i] << " ";
            FRC_INFO(oss.str());
        }

        // Joint vel
        {
            std::ostringstream oss;
            oss << "Joint Vel: ";
            for (int i = 0; i < jointDim_; ++i) oss << robot_backend_raw_state_.joint_vel[i] << " ";
            FRC_INFO(oss.str());
        }
        FRC_INFO("==================================");
    }

private:
    
    bool running_ = true;
    std::shared_ptr<Listener> listener_ = nullptr;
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
    };
    ProgramOptions opts;

    try {
        cxxopts::Options options(exec_name, "Parse robot lowstate");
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

        LowstateParser parser(config, opts.hands_type);
        parser.spin();

    } catch (const std::exception& e) {
        FRC_ERROR("[Main] Failed to construct MinimalMujocoViewer: " << e.what());
        return 1;
    }
    return 0;
}
