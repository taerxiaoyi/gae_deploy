#pragma once

#include <string>
#include <memory>
#include <algorithm>
#include <functional>
#include <unordered_map>
#include "sim2/real/head_gimbal_backend/base_head_gimbal_backend.h"

class HeadGimbalBackendRegistry {
public:
    using Creator = std::function<std::unique_ptr<BaseHeadGimbalBackend>(std::shared_ptr<const BaseRobotConfig>)>;

    static HeadGimbalBackendRegistry& instance() {
        static HeadGimbalBackendRegistry inst;
        return inst;
    }

    void registerHeadGimbalBackend(std::string name, Creator fn) {
        normalize(name);
        creators_[name] = fn;
    }

    std::unique_ptr<BaseHeadGimbalBackend> create(std::shared_ptr<const BaseRobotConfig> cfg)
    {
        std::string name  = cfg->head_gimbal_type;
        normalize(name);

        auto it = creators_.find(name);
        if (it == creators_.end()) {
            FRC_ERROR("[HeadGimbalBackendRegistry.create] predefine:unknown_head_gimbal_backend_type: " << name);
            throw std::runtime_error("Unknown head gimbal backend type: " + name);
        }
        DBG_INFO("[HeadGimbalBackendRegistry.create] create head gimbal backend type: " << name);
        return it->second(cfg); 
    }

private:
    std::unordered_map<std::string, Creator> creators_;

    static void normalize(std::string& s) {
        std::transform(s.begin(), s.end(), s.begin(), ::tolower);
    }
};

