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
#include "tasks/utils/mocap/MocapUEHeadGimbalData.h"

class MocapMsgSubscriber {
public:
    MocapMsgSubscriber(std::shared_ptr<const BaseRobotConfig> cfg,
                       bool enable_body = true,
                       bool enable_hand = true,
                       bool enable_cmd  = false,
                       bool enable_head_gimbal  = false);
    ~MocapMsgSubscriber();

    // --- UE body pose subscribe ---
    WR_GAE_MocapUE_Msg subscribe() const;
    bool ready() const { return has_msg_.load(std::memory_order_acquire); }

    // --- UE hand subscribe ---
    MocapUEHandData_Msg subscribeHand() const;
    bool handReady() const { return has_hand_msg_.load(std::memory_order_acquire); }

    // --- UE CMD subscribe ---
    MocapUECMDData_Msg subscribeCmd() const;
    bool cmdReady() const { return has_cmd_msg_.load(std::memory_order_acquire); }

    // --- UE Head Gimbal subscribe ---
    MocapUEHeadGimbalData_MocapUEHeadGimbalMsg scribeHeadGimbal() const;
    bool headGimbalReady() const { return has_head_gimbal_msg_.load(std::memory_order_acquire); }

    // freeze
    void setFreezeMocap(bool enable){
        freeze_mocap_.store(enable, std::memory_order_release);
    }

    bool isForzen() const {
        return freeze_mocap_.load(std::memory_order_acquire);
    }

private:
    // --- DDS utils ---
    dds_entity_t createParticipant(int domain_id, const std::string& error_msg);
    dds_entity_t createTopic(dds_entity_t participant, const dds_topic_descriptor_t* desc, const std::string& name, const std::string& error_msg);
    dds_entity_t createReader(dds_entity_t participant, dds_entity_t topic, void (*cb)(dds_entity_t, void*), const std::string& error_msg);

    void waitForInit();

    static void onDataAvailable(dds_entity_t reader, void* arg);
    static void onHandAvailable(dds_entity_t reader, void* arg);
    static void onCmdAvailable(dds_entity_t reader, void* arg);
    static void onHeadGimbalAvailable(dds_entity_t reader, void* arg);

private:
    bool enable_body_, enable_hand_, enable_cmd_, enable_head_gimbal_;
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


    // head_gimbal
    dds_entity_t head_gimbal_topic_{0};
    dds_entity_t head_gimbal_reader_{0};
    MocapUEHeadGimbalData_MocapUEHeadGimbalMsg last_head_gimbal_msg_{};
    std::atomic<bool> has_head_gimbal_msg_{false};

    // if static mode
    std::atomic<bool> freeze_mocap_{false};
};
