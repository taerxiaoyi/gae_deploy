#include <cmath>
#include <memory>
#include <string>
#include <vector>
#include <algorithm>
#include <stdexcept>
#include <mujoco/mujoco.h>
#include "utility/cli.h"
#include "utility/timer.h"
#include "utility/cxxopts.hpp"
#include "sim2/base_env_attribute.h"
#include "sim2/real/robot_backend/robot_backend_registry.h"

struct JointLimit {
  std::string name;
  double lower; // rad
  double upper; // rad
};

class BaseMujocoLocal {
public:
  BaseMujocoLocal() {
    tools::checkMujucoVersion();
  }

  void loadXMLFile(std::string xml_path) {
    char error[1000] = "";
    mj_model_ = mj_loadXML(xml_path.c_str(), nullptr, error, 1000);
    if (!mj_model_) {
      FRC_ERROR("[BaseMujocoLocal.loadXMLFile] Failed to load XML: " << error);
      std::exit(EXIT_FAILURE);
    }
    FRC_INFO("[BaseMujocoLocal.loadXMLFile] Load xml file: " << xml_path.c_str());
    mj_data_ = mj_makeData(mj_model_);

    std::ostringstream qpos_oss;
    for (int i = 0; i < mj_model_->nq; ++i) {
      qpos_oss << mj_data_->qpos[i];
      if (i != mj_model_->nq - 1) qpos_oss << ", ";
    }

    std::ostringstream oss;
    oss << "[BaseMujocoLocal.loadXMLFile] "
      << "XML=" << xml_path
      << " | nq=" << mj_model_->nq
      << " nv=" << mj_model_->nv
      << " njnt=" << mj_model_->njnt
      << " nu=" << mj_model_->nu
      << " | qpos=[" << qpos_oss.str() << "]";

    DBG_INFO(oss.str());
  }

  void getJointsLimits() {
    joint_limits_.clear();
    joint_limits_.reserve(mj_model_->nu);

    for (int i = 0; i < mj_model_->nu; ++i) {
      if (mj_model_->actuator_trntype[i] != mjTRN_JOINT) {
        throw std::runtime_error("Actuator is not directly joint-driven, index: " + std::to_string(i));
      }

      const int joint_id = mj_model_->actuator_trnid[2 * i];
      if (joint_id < 0 || joint_id >= mj_model_->njnt) {
        throw std::runtime_error("Invalid joint id, actuator index: " + std::to_string(i));
      }

      const char* raw_name = mj_id2name(mj_model_, mjOBJ_JOINT, joint_id);
      const std::string name = raw_name ? raw_name : "<unnamed>";

      if (mj_model_->jnt_type[joint_id] != mjJNT_HINGE || !mj_model_->jnt_limited[joint_id]) {
        throw std::runtime_error("Expected a limited hinge joint: " + name);
      }

      const double lower = mj_model_->jnt_range[2 * joint_id];
      const double upper = mj_model_->jnt_range[2 * joint_id + 1];
      if (!std::isfinite(lower) || !std::isfinite(upper) || lower >= upper) {
        throw std::runtime_error("Invalid joint range: " + name);
      }

      joint_limits_.push_back({name, lower, upper});
      FRC_INFO("cmd[" << i << "] = " << name << ", lower = " << lower << ", upper = " << upper << " rad");
    }
  }
  
  const std::vector<JointLimit>& getJointLimits() const {
    return joint_limits_;
  }

protected:
  mjModel* mj_model_ = nullptr;
  mjData* mj_data_ = nullptr;

  std::vector<JointLimit> joint_limits_;
};

struct JointTestOptions {
  int joint_index = -1;       // -1: test all joints
  float amplitude = 0.5f;     // rad
  float soft_margin = 0.05f;  // rad
  float min_motion = 0.02f;   // rad
  float segment_time = 2.0f;  // s
  float max_speed = 0.5f;     // rad/s
};

class JointManipulation: public BaseMujocoLocal, public BaseEnvAttribute
{
public:
  JointManipulation(std::shared_ptr<BaseRobotConfig> cfg, JointTestOptions test_options)
                  : BaseMujocoLocal(),
                    BaseEnvAttribute(cfg),
                    test_options_(test_options)
  {
    BaseEnvAttribute::initAttribute();

    if (jointDim_ <= 0) throw std::runtime_error("Invalid jointDim");
    if (cfg_->default_angles.size() != jointDim_ ||  jointPGain.size() != jointDim_ || jointDGain.size() != jointDim_) {
      throw std::runtime_error("default_angles/jointPGain/jointDGain size does not match jointDim");
    }

    BaseMujocoLocal::loadXMLFile(cfg_->getXMLPath(hands_type_));
    BaseMujocoLocal::getJointsLimits();
    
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
      FRC_ERROR("[JointManipulation.spin] Failed to get initial robot state");
      return;
    }

    robot_backend_action_.joint_pos = robot_backend_raw_state_.joint_pos;
    robot_backend_action_.joint_vel.setZero();
    robot_backend_action_.torque.setZero();
    robot_backend_action_.kp = jointPGain;
    robot_backend_action_.kd = jointDGain;
    
    // move robot to default pose 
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

    const float minimum_duration = 1.875f * max_delta / test_options_.max_speed;
    const float duration = std::max(nominal_duration, minimum_duration);
    const int num_step = std::max(1, static_cast<int>(std::ceil(duration / control_dt_)));

    FRC_INFO("Move to " << description << ", duration = " << duration << " s");

    RateLimiter rate(1.0 / control_dt_, "joint manipulation");

    for (int step = 0; step < num_step; ++step) {
      const float u = static_cast<float>(step + 1) / static_cast<float>(num_step);
      const float s = smoothStep(u);
      const float ds_du = smoothStepDerivative(u);

      robot_backend_action_.joint_pos = start + delta * s;
      robot_backend_action_.joint_vel.setZero();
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

    FRC_INFO("[JointManipulation.testSingleJoint] Testing cmd[" << index << "] = " << limit.name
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
      FRC_INFO("[JointManipulation.testSingleJoint] Skip positive direction for " << limit.name);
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
    cxxopts::Options options(exec_name, "Joint rotation test program");
    tools::addCommonRobotOptions(options);

    options.add_options("program")
      ("test_joint", "Joint index, -1 means all joints", cxxopts::value<int>()->default_value("-1"))
      ("test_amplitude", "Test amplitude in rad", cxxopts::value<float>()->default_value("0.15"))
      ("soft_margin", "Margin from hard limits in rad", cxxopts::value<float>()->default_value("0.05"))
      ("segment_time", "Nominal segment duration in seconds", cxxopts::value<float>()->default_value("2.0"))
      ("max_speed", "Maximum target speed in rad/s", cxxopts::value<float>()->default_value("0.5"));

    auto result = options.parse(argc, argv);
    if (tools::handleCommonCliFlow(result, options)) return 0;
    if (!tools::getCommonOpts(opts, result)) return -1;

    test_options.joint_index  = result["test_joint"].as<int>();
    test_options.amplitude    = result["test_amplitude"].as<float>();
    test_options.soft_margin  = result["soft_margin"].as<float>();
    test_options.segment_time = result["segment_time"].as<float>();
    test_options.max_speed    = result["max_speed"].as<float>();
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



