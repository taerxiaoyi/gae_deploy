// ========== src/config/BaseRobotConfig.cpp ==========
#include "config/BaseRobotConfig.h"

BaseRobotConfig::BaseRobotConfig(const std::string& yaml_path) {
    DBG_INFO("[BaseRobotConfig.Const] Load Config file path " << yaml_path);
    YAML::Node child = YAML::LoadFile(yaml_path);
    if (!child["include"]) {
        root_ = child;
        return;
    }

    const std::string parent_path = getPath(child["include"].as<std::string>());
    YAML::Node parent = YAML::LoadFile(parent_path);
    child.remove("include");
    checkRequiredChild(parent, child, yaml_path);
    root_ = mergeNode(parent, child);
}

YAML::Node BaseRobotConfig::mergeNode(const YAML::Node& parent, const YAML::Node& child) const {
    if (!parent) return child;
    if (!child) return parent;

    if (parent.IsMap() && child.IsMap()) {
        YAML::Node result = YAML::Clone(parent);
        for (auto it : child) {
            const std::string key = it.first.as<std::string>();
            result[key] = mergeNode(parent[key], it.second);
        }
        return result;
    }
    return child;
}

void BaseRobotConfig::checkRequiredChild(const YAML::Node& parent,
                                         const YAML::Node& child,
                                         const std::string& yaml_path) {
    if (!parent["__required_fields__"]) return;
    for (const auto& item : parent["__required_fields__"]) {
        const std::string path = item.as<std::string>();
        if (!hasPath(child, path)) {
            FRC_ERROR("[BaseRobotConfig.checkRequiredChild] Field `" << path << "` must be explicitly defined in child config: " << yaml_path);
            throw std::runtime_error("Field `" + path + "` must be explicitly defined in child config: " + yaml_path);
        }
    }
}

bool BaseRobotConfig::hasPath(const YAML::Node& node, const std::string& path) const {
    YAML::Node cur = node;
    std::stringstream ss(path);
    std::string key;

    while (std::getline(ss, key, '.')) {
        if (!cur || !cur[key]) {
            return false;
        }
        cur = cur[key];
    }
    return true;
}

const YAML::Node& BaseRobotConfig::raw() const {
    return root_;
}

float BaseRobotConfig::getPolicyDt() const {
    return simulation_dt * control_decimation;
}

void BaseRobotConfig::resolvePathsWithBaseDir(YAML::Node& node) const{
    if (!node["base_dir_path"]) return;
    std::string base_dir_path = node["base_dir_path"].as<std::string>();

    auto isAbsolute = [](const std::string& path) {
        return path.empty() ? false : path[0] == '/' || path.find(":") != std::string::npos;
    };

    auto join = [&](const std::string& path) {
        if (path.empty() || isAbsolute(path)) return path;
        if (base_dir_path.back() == '/')
            return base_dir_path + path;
        else
            return base_dir_path + "/" + path;
    };

    const std::vector<std::string> keys = {
        "override_yaml_path",
        "policy_path",
        "engine_path",
        "json_path",
        "openvino_path"
    };

    for (const auto& key : keys) {
        if (!node[key]) continue;
        const auto& val = node[key];
        if (!val.IsScalar()) continue;
        node[key] = join(val.as<std::string>());
    }
}

YAML::Node BaseRobotConfig::getTaskNode(const std::string& task_name) const {
    if (!root_["tasks"]) {
        FRC_ERROR("[BaseRobotConfig.getTaskNode] no 'tasks' section in yaml" );
        throw std::runtime_error("no 'tasks' section in yaml");
    }
    if (!root_["tasks"][task_name]) {
        FRC_ERROR("[BaseRobotConfig.getTaskNode] task '" << task_name  << "' not found in yaml");
        throw std::runtime_error("task '" + task_name + "' not found in yaml");
    }

    YAML::Node task_node = root_["tasks"][task_name];

    if (!task_node) {
        FRC_ERROR("[BaseRobotConfig.getTaskNode] task '" << task_name << "' not found in yaml");
        throw std::runtime_error("task '" + task_name + "' not found in yaml");
    }

    resolvePathsWithBaseDir(task_node);

    // ===== optional merge =====
    if (task_node["override_yaml_path"]) {
        std::string raw_path = task_node["override_yaml_path"].as<std::string>();
        std::string external_path = getPath(raw_path);

        if (std::filesystem::exists(external_path) && std::filesystem::is_regular_file(external_path)) {
            try {
                YAML::Node external_cfg = YAML::LoadFile(external_path);
                task_node.remove("override_yaml_path");
                task_node = mergeNode(task_node, external_cfg);
                DBG_INFO("[BaseRobotConfig.getTaskNode] merged optional config: " << external_path);
            } catch (const std::exception& e) {
                FRC_ERROR("[BaseRobotConfig.getTaskNode] failed to parse yaml: " << external_path << " | " << e.what());
                throw std::runtime_error("failed to parse yaml: '" + external_path + " | "+ e.what());
            }
        } else {
            FRC_WARN("[BaseRobotConfig.getTaskNode] optional override_yaml_path not found: " << external_path << " (skip merge)");
        }
    }

    return task_node;
}

std::string BaseRobotConfig::getXMLPath(const std::string& hands_type) const {
    if (!root_["xml_variants"]) {
        FRC_ERROR("[BaseRobotConfig.getXMLPath] `xml_variants` is not defined in config");
        throw std::runtime_error("`xml_variants` is not defined in config");
    }

    const YAML::Node& variants = root_["xml_variants"];

    if (!variants[hands_type]) {
        FRC_ERROR("[BaseRobotConfig.getXMLPath] hands type `" << hands_type << "` not found in xml_variants");
        throw std::runtime_error("hands type `" + hands_type + "` not found in xml_variants");
    }

    return getPath(variants[hands_type].as<std::string>());
}

void BaseRobotConfig::checkHandTypeValidity(const std::string& hands_type) const {
    if (!root_["xml_variants"]) {
        FRC_ERROR("[BaseRobotConfig.checkHandTypeValidity] `xml_variants` is not defined in config");
        throw std::runtime_error("`xml_variants` is not defined in config");
    }

    const YAML::Node& variants = root_["xml_variants"];

    if (!variants[hands_type]) {
        FRC_ERROR("[BaseRobotConfig.checkHandTypeValidity] hands type `" << hands_type << "` not found in xml_variants");
        throw std::runtime_error("hands type `" + hands_type + "` not found in xml_variants");
    }

}

HandConfig BaseRobotConfig::getHandsConfig(const std::string& hands_type) const {
    auto it = hand_map.find(hands_type);
    if (it == hand_map.end()) {
        FRC_ERROR("[BaseRobotConfig.getHandsConfig] hands type `" << hands_type << "` not found in hand_map");
        throw std::runtime_error("hands type `" + hands_type + "` not found in hand_map");
    }
    return it->second;
}

RobotConfig BaseRobotConfig::getRobotConfig(const std::string& robot_type) const {
    auto it = robot_map.find(robot_type);
    if (it == robot_map.end()) {
        FRC_ERROR("[BaseRobotConfig.getRobotConfig] hands type `" << robot_type << "` not found in robot_map");
        throw std::runtime_error("robot type `" + robot_type + "` not found in robot_map");
    }
    return it->second;
}

GimbalConfig BaseRobotConfig::getHeadGimbalConfig(const std::string& head_gimbal_type) const {
    auto it = gimbal_map.find(head_gimbal_type);
    if (it == gimbal_map.end()) {
        FRC_ERROR("[BaseRobotConfig.getHeadGimbalConfig] gimbal type `" << head_gimbal_type << "` not found in gimbal_map");
        throw std::runtime_error("gimbal type `" + head_gimbal_type + "` not found in gimbal_map");
    }
    return it->second;
}

HttpControlConfig BaseRobotConfig::getHttpControlConfig() const {
    return http_control;
}

WebGateWayConfig BaseRobotConfig::getWebGateWayConfig() const {
    return web_gateway;
}

HttpControlConfig BaseRobotConfig::getLocalControlConfig() const {
    return local_control;
}

HttpControlConfig BaseRobotConfig::getSubMocapConfig() const {
    return sub_mocap;
}

YAML::Node BaseRobotConfig::getBodyPartsDofNode() const {
    if (!root_["body_parts_dof"]) {
        FRC_ERROR("[BaseRobotConfig.getBodyPartsDofNode] no 'body_parts_dof' section in yaml" );
        throw std::runtime_error("no 'body_parts_dof' section in yaml");
    }
    return root_["body_parts_dof"];
}



