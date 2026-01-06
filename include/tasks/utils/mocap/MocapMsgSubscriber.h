#pragma once

#include <array>
#include <vector>
#include <memory>
#include <thread>
#include <chrono>
#include <cstring>
#include <Eigen/Dense>
#include "dds/dds.h"
#include "utility/logger.h"
#include "config/BaseRobotConfig.h"
#include "tasks/utils/mocap/MocapUEMsg.h"
#ifdef USE_ENCRYPTION
#include "hasp_watcher.h"
#endif

class MocapMsgSubscriber {
public:
    MocapMsgSubscriber(float fps, int length, std::shared_ptr<const BaseRobotConfig> cfg);
    ~MocapMsgSubscriber();
    WR_GAE_MocapUE_Msg subscribe();

private:
    float fps_;
    int length_;
    std::shared_ptr<const BaseRobotConfig> cfg_;

    // DDS related
    dds_entity_t participant_{0};
    dds_entity_t topic_{0};
    dds_entity_t reader_{0};

    WR_GAE_MocapUE_Msg last_msg_;  
    bool has_msg_{false};                

    // hands related
    int msg_fps_{0};
    int msg_hands_{0};

    static constexpr int MAX_SAMPLES = 1;
};

