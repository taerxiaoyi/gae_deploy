#include "runtime/runtime_status.h"

void RuntimeStatus::setPhase(RuntimePhase phase) {
  phase_.store(phase);
}

RuntimePhase RuntimeStatus::getPhase() const {
  return phase_.load();
}

std::string RuntimeStatus::getPhaseName() const {
  switch (getPhase()) {
    case RuntimePhase::ProgramStarting: return "Program starting";
    case RuntimePhase::SendingZeroTorqueAndWaitingReadyPoseSignal: return "Sending zero torque and waiting for ready pose signal";
    case RuntimePhase::MovingHandsToSafePose: return "Moving hands to safe pose";
    case RuntimePhase::MovingToDefaultPose: return "moving robot to default pose";
    case RuntimePhase::WaitingMocapData: return "Waiting for mocap data";
    case RuntimePhase::WaitingHandsMocapData: return "Waiting for hands data";
    case RuntimePhase::WaitingStartSignal: return "Waitng for start button";
    case RuntimePhase::PolicyRunning: return "Policy running";
    case RuntimePhase::EmergencyStopped: return "Emergency stop";
    case RuntimePhase::Stopped: return "Stopped";
  }
  return "unknown";
}

void RuntimeStatus::setError(const std::string& error) {
  if (!telemetry_enabled_) return;
  std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
  if (!lock.owns_lock()) return;
  snapshot_.last_error = error;
}

void RuntimeStatus::setRuntimeInfo(const std::string& mode,
                                   const std::string& inference_engine,
                                   const std::string& precision,
                                   const std::string& device) {
  if (!telemetry_enabled_) return;
  std::lock_guard<std::mutex> lock(mutex_);
  snapshot_.mode = mode;
  snapshot_.inference_engine = inference_engine;
  snapshot_.precision = precision;
  snapshot_.device = device;
}

void RuntimeStatus::setCurrentTask(const std::string& task) {
  if (!telemetry_enabled_) return;
  std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
  if (!lock.owns_lock()) return;
  snapshot_.current_task = task;
}

void RuntimeStatus::setPerformance(double control_hz, double latency_ms, double stddev_ms) {
  if (!telemetry_enabled_) return;
  std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
  if (!lock.owns_lock()) return;
  snapshot_.control_hz = control_hz;
  snapshot_.inference_latency_ms = latency_ms;
  snapshot_.inference_stddev_ms = stddev_ms;
}

void RuntimeStatus::updateRobot(
    bool connected,
    bool policy_alive,
    uint64_t lowstate_age_ms,
    uint64_t tick,
    const std::vector<float>& joint_position,
    const std::vector<float>& joint_velocity,
    const std::vector<float>& root_quat,
    const std::vector<float>& root_ang_vel,
    const std::vector<float>& root_lin_acc) {
  if (!telemetry_enabled_) return;
  // Dashboard telemetry must never block the control loop.
  std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
  if (!lock.owns_lock()) return;
  snapshot_.robot_connected = connected;
  snapshot_.policy_alive    = policy_alive;
  snapshot_.lowstate_age_ms = lowstate_age_ms;
  snapshot_.robot_tick      = tick;
  snapshot_.joint_position  = joint_position;
  snapshot_.joint_velocity  = joint_velocity;
  snapshot_.root_quat       = root_quat;
  snapshot_.root_ang_vel    = root_ang_vel;
  snapshot_.root_lin_acc    = root_lin_acc;
}

void RuntimeStatus::updateJointTarget(const std::vector<float>& joint_target, const std::vector<float>& joint_torque) {
  if (!telemetry_enabled_) return;
  std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
  if (!lock.owns_lock()) return;
  snapshot_.joint_target = joint_target;
  snapshot_.joint_torque = joint_torque;
}

void RuntimeStatus::updateMocap(const std::vector<float>& keypoints) {
  if (!telemetry_enabled_) return;
  std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
  if (!lock.owns_lock()) return;
  snapshot_.mocap_keypoints = keypoints;
  ++snapshot_.mocap_sequence;
}

RuntimeStatusSnapshot RuntimeStatus::getSnapshot() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return snapshot_;
}

