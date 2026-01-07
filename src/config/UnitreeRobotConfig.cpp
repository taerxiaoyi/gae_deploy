// ========== src/config/UnitreeRobotConfig.cpp ==========
#include "config/UnitreeRobotConfig.h"

UnitreeRobotConfig::UnitreeRobotConfig(const std::string& yaml_path)
    : root_(YAML::LoadFile(yaml_path))  // 初始化 YAML 配置节点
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
    
    // ========== 路径信息 ==========
    xml_path    = getPath(root_["xml_path"].as<std::string>());

    // ========== 自定义参数 ==========
    robot_name = root_["robot_name"].as<std::string>();
}

const YAML::Node& UnitreeRobotConfig::raw() const {
    return root_;
}

float UnitreeRobotConfig::getPolicyDt() const {
    return simulation_dt * control_decimation;
}

YAML::Node UnitreeRobotConfig::getTaskNode(const std::string& task_name) const {
    if (!root_["tasks"]) {
        throw std::runtime_error("[UnitreeRobotConfig] no 'tasks' section in yaml");
    }
    if (!root_["tasks"][task_name]) {
        throw std::runtime_error(
            "[UnitreeRobotConfig] task '" + task_name + "' not found in yaml");
    }
    return root_["tasks"][task_name];
}

