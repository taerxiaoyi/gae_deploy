#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "utility/cli.h"
#include "utility/timer.h"
#include "utility/tools.h"
#include "utility/cxxopts.hpp"
#include "sim2/base_env_attribute.h"
#include "sim2/real/robot_backend/robot_backend_registry.h"
#include "sim2/simulator/base_mujoco.h"

struct JointTestOptions {
  int joint_index = -1;       // -1: test all joints
  float amplitude = 0.5f;    // rad
  float soft_margin = 0.05f;  // rad
  float min_motion = 0.02f;   // rad
  float segment_time = 2.0f;  // s
  float max_speed = 0.5f;     // rad/s
};

class JointManipulation: public BaseMujoco, public BaseEnvAttribute
{
public:
  JointManipulation(std::shared_ptr<BaseRobotConfig> cfg,
                 JointTestOptions test_options)
                  : BaseMujoco(),
                    BaseEnvAttribute(cfg),
                    test_options_(test_options)
  {
    headless_ = true;
    BaseEnvAttribute::initAttribute();

    if (jointDim_ <= 0) throw std::runtime_error("Invalid jointDim");
    if (cfg_->default_angles.size() != jointDim_ ||  jointPGain.size() != jointDim_ || jointDGain.size() != jointDim_) {
      throw std::runtime_error("default_angles/jointPGain/jointDGain size does not match jointDim");
    }

    BaseMujoco::loadXMLFile(cfg_->getXMLPath(hands_type_));
    BaseMujoco::getJointsLimits();
    
    if (static_cast<int>(getJointLimits().size()) != jointDim_) {
      throw std::runtime_error("XML actuator count does not match jointDim: xml = "  + std::to_string(getJointLimits().size()) + ", jointDim = " + std::to_string(jointDim_));
    }

    if (test_options_.joint_index < -1 || test_options_.joint_index >= jointDim_) {
      throw std::runtime_error("Invalid --test-joint index: " + std::to_string(test_options_.joint_index));
    }
    
    if (test_options_.amplitude <= 0.0f ||
        test_options_.soft_margin < 0.0f ||
        test_options_.min_motion <= 0.0f ||
        test_options_.segment_time <= 0.0f ||
        test_options_.max_speed <= 0.0f) {
      throw std::runtime_error("Invalid joint test parameters");
    }

    robot_backend_raw_state_ = CustomTypes::RobotBackendRawState(jointDim_);
    robot_backend_action_    = CustomTypes::RobotBackendAction(jointDim_, handsDim_);
    robot_backend_           = RobotBackendRegistry::instance().create(cfg_);
    robot_backend_->initChannel();
    robot_backend_->waitForLowState();
  }

  void spin() {
    // update robot low state
    if (!robot_backend_->getRawState(robot_backend_raw_state_)) {
      FRC_ERROR("Failed to get initial robot state");
      return;
    }

    robot_backend_action_.joint_pos = robot_backend_raw_state_.joint_pos;
    robot_backend_action_.joint_vel.setZero();
    robot_backend_action_.torque.setZero();
    robot_backend_action_.kp = jointPGain;
    robot_backend_action_.kd = jointDGain;
    
    // move to default pose 
    moveToTarget(cfg_->default_angles, 2.0f, "default pose");

    if (test_options_.joint_index >= 0) {
      testSingleJoint(static_cast<size_t>(test_options_.joint_index));
    } else {
      for (size_t i = 0; i < getJointLimits().size(); ++i) {
        testSingleJoint(i);
      }
    }

    FRC_INFO("All selected joint tests completed");

    // keep default pose
    robot_backend_action_.joint_pos = cfg_->default_angles;
    robot_backend_action_.joint_vel.setZero();
    robot_backend_action_.kp        = jointPGain;
    robot_backend_action_.kd        = jointDGain;
    robot_backend_action_.torque.setZero();

    RateLimiter rate(1.0 / control_dt_, "joint manipulation");
    while (true) {
      robot_backend_->sendAction(robot_backend_action_);
      rate.wait();
    }
  }

private:
  static float smoothStep(float u) {
    u = std::clamp(u, 0.0f, 1.0f);
    return u * u * u * (10.0f - 15.0f * u + 6.0f * u * u);
  }

  static float smoothStepDerivative(float u) {
    u = std::clamp(u, 0.0f, 1.0f);
    return 30.0f * u * u * (1.0f - u) * (1.0f - u);
  }

  void moveToTarget(const Eigen::VectorXf& target, float nominal_duration, const std::string& description) {
    const Eigen::VectorXf start = robot_backend_action_.joint_pos;
    const Eigen::VectorXf delta = target - start;
    const float max_delta = delta.cwiseAbs().maxCoeff();

    // 五次曲线最大速度为 1.875 * delta / duration。
    const float minimum_duration = 1.875f * max_delta / test_options_.max_speed;
    const float duration = std::max(nominal_duration, minimum_duration);
    const int num_step = std::max(1, static_cast<int>(std::ceil(duration / control_dt_)));

    FRC_INFO("Move to " << description << ", duration = " << duration << " s");

    RateLimiter rate(1.0 / control_dt_, "joint manipulation");

    for (int step = 0; step < num_step; ++step) {
      const float u = static_cast<float>(step + 1)
                    / static_cast<float>(num_step);
      const float s = smoothStep(u);
      const float ds_du = smoothStepDerivative(u);

      robot_backend_action_.joint_pos = start + delta * s;
      robot_backend_action_.joint_vel = delta * (ds_du / duration);
      robot_backend_action_.kp = jointPGain;
      robot_backend_action_.kd = jointDGain;
      robot_backend_action_.torque.setZero();

      robot_backend_->sendAction(robot_backend_action_);
      rate.wait();
    }

    robot_backend_action_.joint_pos = target;
    robot_backend_action_.joint_vel.setZero();
  }

  void testSingleJoint(size_t index) {
    const auto& limit = getJointLimits().at(index);
    const float reference = cfg_->default_angles[index];

    const float safe_lower = static_cast<float>(limit.lower) + test_options_.soft_margin;
    const float safe_upper = static_cast<float>(limit.upper) - test_options_.soft_margin;

    if (safe_lower >= safe_upper) {
      FRC_ERROR("Skip " << limit.name << ": invalid soft range");
      return;
    }

    if (reference < safe_lower || reference > safe_upper) {
      FRC_ERROR("Skip " << limit.name << ": default angle is outside soft range");
      return;
    }

    const float positive_target = std::min(reference + test_options_.amplitude, safe_upper);
    const float negative_target = std::max(reference - test_options_.amplitude, safe_lower);

    FRC_INFO("Testing cmd[" << index << "] = " << limit.name
             << ", hard range = [" << limit.lower << ", "
             << limit.upper << "] rad"
             << ", soft range = [" << safe_lower << ", "
             << safe_upper << "] rad"
             << ", reference = " << reference
             << ", positive = " << positive_target
             << ", negative = " << negative_target);

    Eigen::VectorXf target = cfg_->default_angles;

    if (positive_target - reference >= test_options_.min_motion) {
      target[index] = positive_target;
      moveToTarget(target, 2.0f, limit.name + " positive");

      target = cfg_->default_angles;
      moveToTarget(target, 1.0f, limit.name + " return");
    } else {
      FRC_INFO("Skip positive direction for " << limit.name);
    }

    if (reference - negative_target >= test_options_.min_motion) {
      target[index] = negative_target;
      moveToTarget(target, 2.0f, limit.name + " negative");

      target = cfg_->default_angles;
      moveToTarget(target, 1.0f, limit.name + " return");
    } else {
      FRC_INFO("Skip negative direction for " << limit.name);
    }
  }

  JointTestOptions test_options_;
  std::shared_ptr<Listener> listener_;
  std::unique_ptr<BaseRobotBackend> robot_backend_;
  CustomTypes::RobotBackendRawState robot_backend_raw_state_;
  CustomTypes::RobotBackendAction robot_backend_action_;
};

std::shared_ptr<BaseRobotConfig> config = nullptr;

int main(int argc, char** argv) {
  const std::string exec_name = tools::getExecFileName(argv);
  ProgramOptions opts;
  JointTestOptions test_options;

  try {
    cxxopts::Options options(exec_name, "Joint test program");
    tools::addCommonRobotOptions(options);

    options.add_options()
        ("test-joint", "Joint index, -1 means all joints", cxxopts::value<int>()->default_value("-1"))
        ("test-amplitude", "Test amplitude in rad", cxxopts::value<float>()->default_value("0.15"))
        ("soft-margin", "Margin from hard limits in rad", cxxopts::value<float>()->default_value("0.05"))
        ("segment-time", "Nominal segment duration in seconds", cxxopts::value<float>()->default_value("2.0"))
        ("max-speed", "Maximum target speed in rad/s", cxxopts::value<float>()->default_value("0.5"));

    auto result = options.parse(argc, argv);
    if (tools::handleCommonCliFlow(result, options)) return 0;
    if (!tools::getCommonOpts(opts, result)) return -1;

    test_options.joint_index  = result["test-joint"].as<int>();
    test_options.amplitude    = result["test-amplitude"].as<float>();
    test_options.soft_margin  = result["soft-margin"].as<float>();
    test_options.segment_time = result["segment-time"].as<float>();
    test_options.max_speed    = result["max-speed"].as<float>();
  } catch (const std::exception& e) {
    FRC_ERROR("[Main] [Argument Parsing Error] " << e.what());
    return 1;
  }

  try {
    auto config = tools::loadConfig(opts.config_name);
    tools::adjustConfigByOpts(config, opts);

    JointManipulation joint(config, test_options);
    joint.spin();
  } catch (const std::exception& e) {
    FRC_ERROR("[Main] Failed to construct joint manipulation: " << e.what());
    return 1;
  }

  return 0;
}



