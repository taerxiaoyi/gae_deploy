#pragma once

#include <atomic>
#include <condition_variable>
#include <mutex>
#include <memory>
#include <thread>

#include "dds/dds.h"
#include "utility/logger.h"
#include "config/BaseRobotConfig.h"
#include "tasks/utils/mocap/MocapUEMsg.h"
#include "tasks/utils/mocap/MocapUEHandData.h"
#include "tasks/utils/mocap/MocapUECMDData.h"

class MocapMsgSubscriber {
public:
    MocapMsgSubscriber(float fps, int length, std::shared_ptr<const BaseRobotConfig> cfg);
    ~MocapMsgSubscriber();

    WR_GAE_MocapUE_Msg subscribe() const;
    bool ready() const { return has_msg_.load(std::memory_order_acquire); }

    // --- hand subscribe ---
    MocapUEHandData_Msg subscribeHand() const;
    bool handReady() const { return has_hand_msg_.load(std::memory_order_acquire); }

    // cmd subscribe
    MocapUECMDData_Msg subscribeCmd() const;
    bool cmdReady() const { return has_cmd_msg_.load(std::memory_order_acquire); }

    // freeze
    void setFreezeMocap(bool enable){
        freeze_mocap_.store(enable, std::memory_order_release);
    }

    bool isForzen() const {
        return freeze_mocap_.load(std::memory_order_acquire);
    }

private:
    static void onDataAvailable(dds_entity_t reader, void* arg);
    static void onHandAvailable(dds_entity_t reader, void* arg);
    static void onCmdAvailable(dds_entity_t reader, void* arg);

private:
    float fps_;
    int   length_;
    std::shared_ptr<const BaseRobotConfig> cfg_;

    // body
    dds_entity_t participant_{0};
    dds_entity_t topic_{0};
    dds_entity_t reader_{0};
    WR_GAE_MocapUE_Msg last_msg_{};
    std::atomic<bool> has_msg_{false};

    std::mutex init_mutex_;
    std::condition_variable init_cv_;
    bool first_msg_received_{false};

    // hand
    dds_entity_t hand_topic_{0};
    dds_entity_t hand_reader_{0};
    MocapUEHandData_Msg last_hand_msg_{};
    std::atomic<bool> has_hand_msg_{false};

    std::mutex hand_init_mutex_;
    std::condition_variable hand_init_cv_;
    bool first_hand_received_{false};

    // cmd
    dds_entity_t cmd_topic_{0};
    dds_entity_t cmd_reader_{0};
    MocapUECMDData_Msg last_cmd_msg_{};
    std::atomic<bool> has_cmd_msg_{false};

    // if static mode
    std::atomic<bool> freeze_mocap_{false};
};

