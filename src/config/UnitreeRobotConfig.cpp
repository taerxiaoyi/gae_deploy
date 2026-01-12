// ========== src/config/UnitreeRobotConfig.cpp ==========
#include "config/UnitreeRobotConfig.h"

UnitreeRobotConfig::UnitreeRobotConfig(const std::string& yaml_path)
    : BaseRobotConfig(yaml_path)
{
    // ========== 基础参数 ==========
    num_actions = root_["num_actions"].as<int>();
    simulation_dt = root_["simulation_dt"].as<float>();
    control_decimation = root_["control_decimation"].as<int>();
    policy_dt = simulation_dt *  control_decimation;
    
    // ========== 控制增益 ==========
    const auto& kps = root_["kps"].as<std::vector<float>>();
    const auto& kds = root_["kds"].as<std::vector<float>>();
    kP = Eigen::Map<const Eigen::VectorXf>(kps.data(), kps.size());
    kD = Eigen::Map<const Eigen::VectorXf>(kds.data(), kds.size());

    // ========== 默认关节角 ==========
    // default angles
    const auto& default_joint_pos_vec  = root_["default_joint_pos"].as<std::vector<float>>();
    default_angles      = Eigen::Map<const Eigen::VectorXf>(default_joint_pos_vec.data(), default_joint_pos_vec.size());
    
    // ========== 自定义参数 ==========
    robot_name = root_["robot_name"].as<std::string>();
}

