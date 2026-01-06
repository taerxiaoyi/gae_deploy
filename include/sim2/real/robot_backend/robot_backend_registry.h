#pragma once
#include <string>
#include <unordered_map>
#include <memory>
#include <functional>
#include <algorithm>
#include "sim2/real/robot_backend/base_robot_backend.h"

class RobotBackendRegistry {
public:
    using Creator = std::function<std::unique_ptr<BaseRobotBackend>(
        std::shared_ptr<const BaseRobotConfig>,
        const std::string&,
        const std::string&)>;

    static RobotBackendRegistry& instance() {
        static RobotBackendRegistry inst;
        return inst;
    }

    void registerBackend(std::string name, Creator fn) {
        normalize(name);
        creators_[name] = fn;
    }

    std::unique_ptr<BaseRobotBackend> create(std::string name,
                                             std::shared_ptr<const BaseRobotConfig> cfg,
                                             const std::string& net,
                                             const std::string& hands)
    {
        normalize(name);

        auto it = creators_.find(name);
        if (it == creators_.end()) {
            FRC_ERROR("[RobotBackendRegistry.create] predefine:unknown_robot_backend_type" << name);
            throw std::runtime_error("Unknown robot backend type: " + name);
        }
        DBG_INFO("[RobotBackendRegistry.create] create robot backend type: " << name);
        return it->second(cfg, net, hands); 
    }

private:
    std::unordered_map<std::string, Creator> creators_;

    static void normalize(std::string& s) {
        std::transform(s.begin(), s.end(), s.begin(), ::tolower);
    }
};

