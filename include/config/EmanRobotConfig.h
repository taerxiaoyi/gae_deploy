// config/EmanRobotConfig.h
#pragma once

#include "config/BaseRobotConfig.h"

class EmanRobotConfig : public BaseRobotConfig {
public:
    explicit EmanRobotConfig(const std::string& yaml_path);
    HandConfig loadHandConfigFromNode(const YAML::Node& node);
    RobotConfig loadRobotConfigFromNode(const YAML::Node& node);
    GimbalConfig loadGimbalConfigFromNode(const YAML::Node& node);
};
