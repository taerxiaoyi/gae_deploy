// config/UnitreeRobotConfig.h
#pragma once

#include "config/BaseRobotConfig.h"

class UnitreeRobotConfig : public BaseRobotConfig {
public:
    explicit UnitreeRobotConfig(const std::string& yaml_path);
    const YAML::Node& raw() const;
    float getPolicyDt() const override;
    YAML::Node getTaskNode(const std::string& task_name) const override;
    
private:
    YAML::Node root_;
};
