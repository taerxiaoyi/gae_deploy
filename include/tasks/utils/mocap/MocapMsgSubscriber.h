#pragma once

#include <vector>
#include <array>
#include <unordered_map>
#include <Eigen/Dense>
#include <memory>
#include <thread>
#include <chrono>
#include <cstring>
#include "dds/dds.h"
#include "tasks/utils/mocap/MocapUEG1Msg.h"
#include "tasks/utils/mocap/MocapMsg.h"
#include "config/BaseRobotConfig.h"
#include "utility/logger.h"
#ifdef USE_ENCRYPTION
#include "hasp_watcher.h"
#endif
class MocapMsgSubscriber {
public:
    MocapMsgSubscriber(float fps, int length, std::shared_ptr<const BaseRobotConfig> cfg);
    ~MocapMsgSubscriber();

    MocapUEG1Data_MocapUEG1Msg subscribe();
    std::unordered_map<std::string, Eigen::VectorXf> subscribeHands();

private:
    // config
    float fps_;
    int length_;
    std::shared_ptr<const BaseRobotConfig> cfg_;

    // DDS related
    dds_entity_t participant_{0};
    dds_entity_t topic_{0};
    dds_entity_t reader_{0};

    MocapUEG1Data_MocapUEG1Msg last_msg_;  
    bool has_msg_{false};                

    // hands related
    int msg_fps_{0};
    int msg_hands_{0};

    static constexpr int MAX_SAMPLES = 1;
};

