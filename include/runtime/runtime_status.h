// runtime/runtime_status.h
#pragma once

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <mutex>
#include "utility/json.hpp"
#include "config/BaseRobotConfig.h" 
#include "tasks/utils/mocap/MocapUEMsg.h"
#include "tasks/utils/mocap/MocapUEMsgV2.h"
using json = nlohmann::json;

enum class RuntimePhase {
  Booting,
  WaitingMocapBodyData,
  WaitingMocapHandData,
  SwitchingDebugMode,
  WaitingRobotState,
  SendingZeroTorqueAndWaitingReadyPoseSignal,
  MovingHandsToSafePose,
  MovingToReadyPose,
  WaitingStartSignal,
  PolicyRunning,
  Stopping,
  Stopped,
  Fault
};

enum class MocapSource {
  None,
  Internal,
  External
};

struct MocapConfig {
  int domain_id;
  std::string mocap_dds_topic, mocap_type;
  bool connected = false;
};

struct MocapFrameSnapshot {
  bool available = false;
  float fps = 0.0f;
  int64_t timestamp = 0;
  std::size_t point_count = 0;
  std::string msg_version;
  std::string bone_version;
  std::array<float, 23 * 3> xyz{};
  std::array<float, 23 * 4> wxyz{};
  std::chrono::steady_clock::time_point received_at;
};

struct RuntimeSnapshot {
  HandConfig hand_cfg;
  RobotConfig robot_cfg;
  GimbalConfig gimbal_cfg;

  std::string mode;
  std::string inference_engine;
  std::string device;
  std::string precision;

  RuntimePhase phase = RuntimePhase::Booting;
  std::string current_task = "none";
  
  float inference_latency_ms = 0.0f;

  std::string last_command;
  std::string last_command_source;
  std::string last_command_result;
  std::string last_error;

  MocapSource active_mocap_source = MocapSource::None;
  int64_t robot_ue_last_msg_age_ms = -1;
  int64_t external_last_msg_age_ms = -1;

  MocapConfig external_mocap;
  MocapConfig internal_mocap;
  std::string mocap_msg_version = "v1";
  std::string bone_version;

  // robotstate
  bool robot_state_available = false;
  int robot_strate_code = -1;
  std::string robot_state_name = "unknown";
};

class RuntimeStatus {
public:
  static RuntimeStatus& instance() {
    static RuntimeStatus status;
    return status;
  }

  RuntimeStatus(const RuntimeStatus&) = delete;
  RuntimeStatus& operator=(const RuntimeStatus&) = delete;

  void initialize(std::shared_ptr<const BaseRobotConfig> cfg);

  RuntimeSnapshot snapshot() const;

  void setPhase(RuntimePhase phase);
  void setTaskName(const std::string& task_name);
  void setActiveMocapSource(MocapSource source);
  void setRobotState(int state_code, const std::string& state_name);
  void setInferenceLatencyMs(float latency_ms);
  void setMocapBoneVersion(const std::string& bone_version);
  void setExternalMocapConnected();
  void setInternalMocapConnected();
  void setExternalMocapFrame(const MocapUE_Msg& msg);
  void setExternalMocapFrame(const MocapUE_MsgV2& msg);
  void setInternalMocapFrame(const MocapUE_Msg& msg);
  void setInternalMocapFrame(const MocapUE_MsgV2& msg);
  void setLastCommand(const std::string& command,
                      const std::string& result,
                      const std::string& source);

  void setFault(const std::string& error);
  std::string toJson() const;
  std::string mocapFramesToJson() const;

private:
  RuntimeStatus() = default;
  static const char* runtimePhaseToString(RuntimePhase phase);
  static const char* mocapSourceToString(MocapSource source);
  static MocapFrameSnapshot makeMocapFrame(const MocapUE_Msg& msg);
  static MocapFrameSnapshot makeMocapFrame(const MocapUE_MsgV2& msg);
  static json mocapFrameToJson(const MocapFrameSnapshot& frame);

private:
  std::shared_ptr<const BaseRobotConfig> cfg_; 
  mutable std::mutex mutex_;
  RuntimeSnapshot snapshot_;
  mutable std::mutex external_mocap_mutex_;
  mutable std::mutex internal_mocap_mutex_;
  MocapFrameSnapshot external_mocap_frame_;
  MocapFrameSnapshot internal_mocap_frame_;
};

