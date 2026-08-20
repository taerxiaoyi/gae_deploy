// runtime/runtime_status.h
#pragma once

#include <mutex>
#include <memory>
#include <nlohmann/json.hpp>
#include "config/BaseRobotConfig.h" 

enum class RuntimePhase {
  Booting,
  WaitingMocapBodyData,
  WaitingMocapHandData,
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
  void setInferenceLatencyMs(float latency_ms);
  void setMocapBoneVersion(const std::string& bone_version);
  void setExternalMocapConnected();
  void setInternalMocapConnected();
  void setLastCommand(const std::string& command,
                      const std::string& result,
                      const std::string& source);

  void setFault(const std::string& error);
  std::string toJson() const;

private:
  RuntimeStatus() = default;
  static const char* runtimePhaseToString(RuntimePhase phase);
  static const char* mocapSourceToString(MocapSource source);

private:
  std::shared_ptr<const BaseRobotConfig> cfg_; 
  mutable std::mutex mutex_;
  RuntimeSnapshot snapshot_;
};

