#pragma once

#include <atomic>
#include <condition_variable>
#include <mutex>
#include <memory>

#include "dds/dds.h"
#include "utility/logger.h"
#include "config/BaseRobotConfig.h"
#include "tasks/utils/mocap/MocapUEMsg.h"

class MocapMsgSubscriber {
public:
    MocapMsgSubscriber(float fps, int length, std::shared_ptr<const BaseRobotConfig> cfg);
    ~MocapMsgSubscriber();
    WR_GAE_MocapUE_Msg subscribe() const;
    bool ready() const { return has_msg_.load(std::memory_order_acquire); }

private:
    static void onDataAvailable(dds_entity_t reader, void* arg);

private:
    float fps_;
    int   length_;
    std::shared_ptr<const BaseRobotConfig> cfg_;

    dds_entity_t participant_{0};
    dds_entity_t topic_{0};
    dds_entity_t reader_{0};
    WR_GAE_MocapUE_Msg last_msg_{};
    std::atomic<bool> has_msg_{false};

    std::mutex init_mutex_;
    std::condition_variable init_cv_;
    bool first_msg_received_{false};
};

