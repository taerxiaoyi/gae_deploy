#pragma once

#include <atomic>
#include <cstdint>
#include <mutex>
#include <vector>
#include "config/BaseRobotConfig.h"

enum class RuntimePhase : uint8_t {
  ProgramStarting,
  SendingZeroTorqueAndWaitingReadyPoseSignal,
  MovingHandsToSafePose,
  MovingToDefaultPose,
  WaitingMocapData,
  WaitingHandsMocapData,
  WaitingStartSignal,
  PolicyRunning,
  EmergencyStopped,
  Stopped,
};

struct RuntimeStatusSnapshot {
  bool robot_connected{false};
  bool policy_alive{false};
  std::string mode;
  std::string inference_engine;
  std::string precision;
  std::string device;
  std::string current_task;
  std::string last_error;
  double control_hz{0.0};
  double inference_latency_ms{0.0};
  double inference_stddev_ms{0.0};
  uint64_t robot_tick{0};
  uint64_t lowstate_age_ms{0};
  std::vector<float> joint_position;
  std::vector<float> joint_velocity;
  std::vector<float> joint_target;
  std::vector<float> joint_torque;
  std::vector<float> root_quat;
  std::vector<float> root_ang_vel;
  std::vector<float> root_lin_acc;
  std::vector<float> mocap_keypoints;
  uint64_t mocap_sequence{0};
};

class RuntimeStatus {
public:
  explicit RuntimeStatus(std::shared_ptr<const BaseRobotConfig> cfg)
      : cfg_(cfg), telemetry_enabled_(cfg->enable_http_control) {}

  void setPhase(RuntimePhase phase);
  RuntimePhase getPhase() const;
  std::string getPhaseName() const;
  bool isTelemetryEnabled() const { return telemetry_enabled_; }

  void setError(const std::string& error);
  void setRuntimeInfo(const std::string& mode,
                      const std::string& inference_engine,
                      const std::string& precision,
                      const std::string& device);
  void setCurrentTask(const std::string& task);
  void setPerformance(double control_hz,
                      double latency_ms,
                      double stddev_ms);
  void updateRobot(bool connected,
                   bool policy_alive,
                   uint64_t lowstate_age_ms,
                   uint64_t tick,
                   const std::vector<float>& joint_position,
                   const std::vector<float>& joint_velocity,
                   const std::vector<float>& root_quat,
                   const std::vector<float>& root_ang_vel,
                   const std::vector<float>& root_lin_acc);
  void updateJointTarget(const std::vector<float>& joint_target,
                         const std::vector<float>& joint_torque);
  void updateMocap(const std::vector<float>& keypoints);
  RuntimeStatusSnapshot getSnapshot() const;

private:
  std::shared_ptr<const BaseRobotConfig> cfg_; 
  const bool telemetry_enabled_;
  std::atomic<RuntimePhase> phase_{RuntimePhase::ProgramStarting};
  mutable std::mutex mutex_;
  RuntimeStatusSnapshot snapshot_;
};

