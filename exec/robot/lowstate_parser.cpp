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
                    : BaseEnvAttribute(cfg)
    {
        listener_ = std::make_shared<Listener>(cfg_);
        robot_backend_raw_state_ = CustomTypes::RobotBackendRawState(jointDim_);
        robot_backend_action_    = CustomTypes::RobotBackendAction(jointDim_, handsDim_);
        robot_backend_           = RobotBackendRegistry::instance().create(cfg_, "eth0");
        robot_backend_->initHgLowstateChannels();
        robot_backend_->setUserInputPtr(listener_);
        robot_backend_->waitForLowState();
    }

    void spin() {
        RateLimiter rate(100.0, "lowstate parser");  // 100 Hz

        while (true) {
            if (robot_backend_->getRawState(robot_backend_raw_state_)) {
                robot_backend_->printRobotStatus();
                robot_backend_->printJoystickStatus();
            }
            rate.wait();
        }
    }

private:
    bool running_ = true;
    std::shared_ptr<Listener> listener_ = nullptr;
    std::unique_ptr<BaseRobotBackend> robot_backend_;
    CustomTypes::RobotBackendRawState robot_backend_raw_state_;
    CustomTypes::RobotBackendAction   robot_backend_action_;
};

std::shared_ptr<BaseRobotConfig> config = nullptr;

int main(int argc, char** argv) {
    std::string exec_name = tools::getExecFileName(argv);
    ProgramOptions opts;

    try {
        cxxopts::Options options(exec_name, "Parse robot lowstate");
        tools::addCommonRobotOptions(options);
        auto result = options.parse(argc, argv);
        if(tools::handleCommonCliFlow(result, options)) return 0;
        if(!tools::getCommonOpts(opts, result)) return -1;
    } catch (const std::exception& e) {
        FRC_ERROR("[Main] [Argument Parsing Error] " << e.what());
        return 1;
    }

    try {
        config = tools::loadConfig(opts.config_name);
        tools::adjustConfigByOpts(config, opts);
        
        LowstateParser parser(config, opts.hands_type);
        parser.spin();

    } catch (const std::exception& e) {
        FRC_ERROR("[Main] Failed to construct MinimalMujocoViewer: " << e.what());
        return 1;
    }
    return 0;
}
