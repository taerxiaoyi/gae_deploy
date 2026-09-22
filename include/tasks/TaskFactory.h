// tasks/TaskFactory.h
#pragma once
#include <string>
#include <memory>
#include <functional>
#include <unordered_map>
#include "tasks/BaseTask.h"
#include "config/BaseRobotConfig.h" 

class TaskFactory {
public:
    static bool exists(const std::string& name);
    static std::shared_ptr<BaseTask> create(
        const std::string& name,
        std::shared_ptr<const BaseRobotConfig> cfg,
        const std::string& device,
        const std::string& hands_type,
        const std::string& inference_engine_type,
        const std::string& precision,
        std::shared_ptr<DataBuffer<CustomTypes::MujocoStateCmd>> mujocoStateCMDBufferPtr);

   static void registerTask(
        const std::string& name,
        const std::function<std::shared_ptr<BaseTask>(
            std::shared_ptr<const BaseRobotConfig>,
            std::string,
            std::string,    // hands type
            std::string,    // inference_engine_type
            std::string,     // precision
            std::shared_ptr<DataBuffer<CustomTypes::MujocoStateCmd>> // mujocoStateCMDBufferPtr
        )>& ctor);
    
        static std::vector<std::string> getAvailableTaskNames();

private:
    static std::unordered_map<std::string,std::function<std::shared_ptr<BaseTask>(
            std::shared_ptr<const BaseRobotConfig>,
            std::string,
            std::string,
            std::string,
            std::string,
            std::shared_ptr<DataBuffer<CustomTypes::MujocoStateCmd>>
        )>>& registry();
};
