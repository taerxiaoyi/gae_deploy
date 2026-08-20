// config/EmanRobotConfig.h
#pragma once

#include "config/BaseRobotConfig.h"

class EmanRobotConfig : public BaseRobotConfig {
public:
    explicit EmanRobotConfig(const std::string& yaml_path);
    HandConfig loadHandConfigFromNode(const YAML::Node& node, const std::string& name);
    RobotConfig loadRobotConfigFromNode(const YAML::Node& node, const std::string& name);
    GimbalConfig loadGimbalConfigFromNode(const YAML::Node& node, const std::string& name);
};
