#pragma once

#include <atomic>
#include <mutex>
#include <memory>
#include <thread>
#include <condition_variable>
#ifdef USE_MUJOCO
#include <mujoco/mujoco.h>
#endif
#include "dds/dds.h"
#include "utility/logger.h"
#include "types/CustomTypes.h"
#include "config/BaseRobotConfig.h"
#include "runtime/runtime_status.h"
#include "tasks/utils/mocap/MocapUEMsg.h"
#include "tasks/utils/mocap/MocapUEMsgV2.h"
#include "tasks/utils/mocap/MocapUEHandData.h"
#include "tasks/utils/mocap/MocapUECMDData.h"
#include "tasks/utils/mocap/MocapUEHeadGimbalData.h"

class MocapMsgSubscriber {
public:
    MocapMsgSubscriber(std::shared_ptr<const BaseRobotConfig> cfg,
                       bool enable_body = true,
                       bool enable_hand = true,
                       bool enable_cmd  = false,
                       bool enable_head_gimbal = false,
                       const std::string& mocapue_msg_version = "v1",
                       const std::string& bone_version = "Cyborg15v1");
    ~MocapMsgSubscriber();

    // --- UE body pose subscribe ---
    MocapUE_Msg subscribeMsg(const std::string& msg_type = "ue", const CustomTypes::RobotData& raw_obs = {}) const;
    MocapUE_MsgV2 subscribeMsgV2(const std::string& msg_type = "ue", const CustomTypes::RobotData& raw_obs = {}) const;
    MocapUE_Msg subscribe15Points(const std::string& msg_type = "ue", const CustomTypes::RobotData& raw_obs = {}) const;
    MocapUE_MsgV2 subscribe23Points(const std::string& msg_type = "ue", const CustomTypes::RobotData& raw_obs = {}) const;
    bool ready() const { 
        return mocapue_msg_version_ == "v1"
            ? has_msg_.load(std::memory_order_acquire)
            : has_msg_v2_.load(std::memory_order_acquire);
    }
    bool localReady() const { 
        if (mocapue_msg_version_ == "v1") return has_local_msg_.load(std::memory_order_acquire);
        if (mocapue_msg_version_ == "v2") return has_local_msg_v2_.load(std::memory_order_acquire);
        return false;
    }

    // --- UE hand subscribe ---
    MocapUEHandData_Msg subscribeHand() const;
    bool handReady() const { return has_hand_msg_.load(std::memory_order_acquire); }

    // --- UE CMD subscribe ---
    MocapUECMDData_Msg subscribeCmd() const;
    bool cmdReady() const { return has_cmd_msg_.load(std::memory_order_acquire); }

    // --- UE Head Gimbal subscribe ---
    MocapUEHeadGimbalData_Msg subscribeHeadGimbal() const;
    bool headGimbalReady() const { return has_head_gimbal_msg_.load(std::memory_order_acquire); }

    // freeze
    void setFreezeMocap(bool enable){
        freeze_mocap_.store(enable, std::memory_order_release);
    }

    bool isFrozen() const {
        return freeze_mocap_.load(std::memory_order_acquire);
    }

    void changeSubscriberMsgSource();

private:
    // --- DDS utils ---
    dds_entity_t createParticipant(int domain_id, const std::string& error_msg);
    dds_entity_t createTopic(dds_entity_t participant, const dds_topic_descriptor_t* desc, const std::string& name, const std::string& error_msg);
    dds_entity_t createReader(dds_entity_t participant, dds_entity_t topic, void (*cb)(dds_entity_t, void*), const std::string& error_msg);

    void waitForInit();

    static void onMsgV1Available(dds_entity_t reader, void* arg);
    static void onMsgV2Available(dds_entity_t reader, void* arg);
    static void onLocalMsgV1Available(dds_entity_t reader, void* arg);
    static void onLocalMsgV2Available(dds_entity_t reader, void* arg);
    static void onHandAvailable(dds_entity_t reader, void* arg);
    static void onCmdAvailable(dds_entity_t reader, void* arg);
    static void onHeadGimbalAvailable(dds_entity_t reader, void* arg);
    static MocapUE_Msg convertV2ToV1(const MocapUE_MsgV2& msg_v2);

private:
    bool enable_body_, enable_hand_, enable_cmd_, enable_head_gimbal_;
    std::string mocapue_msg_version_, expected_bone_version_;
    bool enable_local_ctrl_ = false;
    std::shared_ptr<const BaseRobotConfig> cfg_;

    // body
    dds_entity_t participant_{0};
    dds_entity_t topic_{0};
    dds_entity_t reader_{0};
    MocapUE_Msg last_msg_{};
    std::atomic<bool> has_msg_{false};
    MocapUE_MsgV2 last_msg_v2_{};
    std::atomic<bool> has_msg_v2_{false};
    mutable std::mutex body_msg_mutex_;

    // local body
    dds_entity_t local_participant_{0};
    dds_entity_t local_topic_{0};
    dds_entity_t local_reader_{0};
    MocapUE_Msg last_local_msg_{};
    std::atomic<bool> has_local_msg_{false};
    MocapUE_MsgV2 last_local_msg_v2_{};
    std::atomic<bool> has_local_msg_v2_{false};
    mutable std::mutex body_local_msg_mutex_;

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
    MocapUEHeadGimbalData_Msg last_head_gimbal_msg_{};
    std::atomic<bool> has_head_gimbal_msg_{false};

    // if static mode
    std::atomic<bool> freeze_mocap_{false};

#ifdef USE_MUJOCO
    // mujoco data
    char error[1000] = "Could not load model";
    mjModel* model_;
    mjData* data_; 
#endif

    RobotConfig robot_cfg_;
};