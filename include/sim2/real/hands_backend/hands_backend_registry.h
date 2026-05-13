#pragma once

#include <string>
#include <memory>
#include <algorithm>
#include <functional>
#include <unordered_map>
#include "sim2/real/hands_backend/base_hands_backend.h"

class HandsBackendRegistry {
public:
    using Creator = std::function<std::unique_ptr<BaseHandsBackend>(std::shared_ptr<const BaseRobotConfig>)>;

    static HandsBackendRegistry& instance() {
        static HandsBackendRegistry inst;
        return inst;
    }

    void registerHandsBackend(std::string name, Creator fn) {
        normalize(name);
        creators_[name] = fn;
    }

    std::unique_ptr<BaseHandsBackend> create(std::shared_ptr<const BaseRobotConfig> cfg)
    {
        std::string name  = cfg->hands_type;
        normalize(name);

        auto it = creators_.find(name);
        if (it == creators_.end()) {
            FRC_ERROR("[HandsBackendRegistry.create] predefine:unknown_hands_backend_type: " << name);
            throw std::runtime_error("Unknown hands backend type: " + name);
        }
        DBG_INFO("[HandsBackendRegistry.create] create hands backend type: " << name);
        return it->second(cfg); 
    }

private:
    std::unordered_map<std::string, Creator> creators_;

    static void normalize(std::string& s) {
        std::transform(s.begin(), s.end(), s.begin(), ::tolower);
    }
};

