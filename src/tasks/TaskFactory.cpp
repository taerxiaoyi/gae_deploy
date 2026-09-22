// tasks/TaskFactory.cpp
#include "tasks/TaskFactory.h"

bool TaskFactory::exists(const std::string& name) {
    return registry().count(name) > 0;
}

std::shared_ptr<BaseTask> TaskFactory::create(
    const std::string& name,
    std::shared_ptr<const BaseRobotConfig> cfg,
    const std::string& device,
    const std::string& hands_type,
    const std::string& inference_engine_type,
    const std::string& precision,
    std::shared_ptr<DataBuffer<CustomTypes::MujocoStateCmd>> mujocoStateCMDBufferPtr) 
{
    if (!exists(name)) {
        throw std::runtime_error("[TaskFactory] Task not registered: " + name);
    }
    return registry()[name](cfg, device, hands_type, inference_engine_type, precision, mujocoStateCMDBufferPtr);
}

void TaskFactory::registerTask(
    const std::string& name,
    const std::function<std::shared_ptr<BaseTask>(
        std::shared_ptr<const BaseRobotConfig>,
        std::string,
        std::string,   // hands_type
        std::string,   // inference_engine_type
        std::string,    // precision
        std::shared_ptr<DataBuffer<CustomTypes::MujocoStateCmd>>  // mujocoStateCMDBufferPtr
    )>& ctor) 
{
    registry()[name] = ctor;
}

std::unordered_map<std::string, std::function<std::shared_ptr<BaseTask>(std::shared_ptr<const BaseRobotConfig>, std::string, std::string, std::string, std::string, std::shared_ptr<DataBuffer<CustomTypes::MujocoStateCmd>>)>> &TaskFactory::registry() {
    static std::unordered_map<std::string,
    std::function<std::shared_ptr<BaseTask>(
        std::shared_ptr<const BaseRobotConfig>,
        std::string,
        std::string,
        std::string,
        std::string,
        std::shared_ptr<DataBuffer<CustomTypes::MujocoStateCmd>>)>> instance;
    return instance;
}

std::vector<std::string> TaskFactory::getAvailableTaskNames() {
    std::vector<std::string> names;
    for (const auto& [name, _] : registry()) {
        names.push_back(name);
    }
    return names;
}

