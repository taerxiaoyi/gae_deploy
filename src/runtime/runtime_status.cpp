// runtime/runtime_status.cpp
#include "runtime/runtime_status.h"

void RuntimeStatus::initialize(std::shared_ptr<const BaseRobotConfig> cfg) {
  std::lock_guard<std::mutex> lock(mutex_);

  cfg_ = cfg;
  snapshot_ = RuntimeSnapshot{};
  snapshot_.robot_cfg  = cfg->getRobotConfig(cfg->robot_name);
  snapshot_.hand_cfg   = cfg->getHandsConfig(cfg->hands_type);
  snapshot_.gimbal_cfg = cfg->getHeadGimbalConfig(cfg->head_gimbal_type);

  const auto& terminal_cfg = cfg->terminal_config;
  snapshot_.mode = terminal_cfg.mode;
  snapshot_.inference_engine = terminal_cfg.inference_engine_type;
  snapshot_.precision = terminal_cfg.precision;
  snapshot_.device = terminal_cfg.device;
  snapshot_.phase = RuntimePhase::Booting;

  // mocap config
  snapshot_.mocap_msg_version = cfg->mocap_ue5_msg_version;
  snapshot_.external_mocap.domain_id = cfg->mocap_domain_id;
  snapshot_.external_mocap.mocap_dds_topic = cfg->mocap_ue5_topic;
  snapshot_.internal_mocap.domain_id = cfg->mocap_domain_id;
  snapshot_.internal_mocap.mocap_dds_topic = cfg->mocap_local_topic;
}

RuntimeSnapshot RuntimeStatus::snapshot() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return snapshot_;
}

void RuntimeStatus::setPhase(RuntimePhase phase) {
  std::lock_guard<std::mutex> lock(mutex_);
  snapshot_.phase = phase;
}

void RuntimeStatus::setTaskName(const std::string& task_name) {
  std::lock_guard<std::mutex> lock(mutex_);
  snapshot_.current_task = task_name;
}

void RuntimeStatus::setActiveMocapSource(MocapSource source) {
  std::lock_guard<std::mutex> lock(mutex_);
  snapshot_.active_mocap_source = source;
}

void RuntimeStatus::setInferenceLatencyMs(float latency_ms) {
  std::lock_guard<std::mutex> lock(mutex_);
  snapshot_.inference_latency_ms = latency_ms;
}

void RuntimeStatus::setLastCommand(const std::string& command,
                                   const std::string& result,
                                   const std::string& source) {
  std::lock_guard<std::mutex> lock(mutex_);
  snapshot_.last_command = command;
  snapshot_.last_command_result = result;
  snapshot_.last_command_source = source;
}

void RuntimeStatus::setMocapBoneVersion(const std::string& bone_version) {
  std::lock_guard<std::mutex> lock(mutex_);
  snapshot_.bone_version = bone_version;
}

void RuntimeStatus::setExternalMocapConnected() {
  std::lock_guard<std::mutex> lock(mutex_);
  snapshot_.external_mocap.connected = true; 
}

void RuntimeStatus::setInternalMocapConnected() {
  std::lock_guard<std::mutex> lock(mutex_);
  snapshot_.internal_mocap.connected = true; 
}

void RuntimeStatus::setFault(const std::string& error) {
  std::lock_guard<std::mutex> lock(mutex_);
  snapshot_.phase = RuntimePhase::Fault;
  snapshot_.last_error = error;
}

const char* RuntimeStatus::runtimePhaseToString(RuntimePhase phase) {
  switch (phase) {
    case RuntimePhase::Booting:
      return "booting";

    case RuntimePhase::WaitingMocapBodyData:
      return "Waiting for mocap body data";
    
    case RuntimePhase::WaitingMocapHandData:
      return "Waiting for mocap hands data";

    case RuntimePhase::WaitingRobotState:
      return "Waiting for robot lowstate data";

    case RuntimePhase::SendingZeroTorqueAndWaitingReadyPoseSignal:
      return "waiting_ready_pose_signal";

    case RuntimePhase::MovingHandsToSafePose:
      return "moving_hands_to_safe_pose";

    case RuntimePhase::MovingToReadyPose:
      return "moving_to_default_pose";

    case RuntimePhase::WaitingStartSignal:
      return "waiting_start_signal";

    case RuntimePhase::PolicyRunning:
      return "policy_running";

    case RuntimePhase::Stopping:
      return "stopping";

    case RuntimePhase::Stopped:
      return "stopped";

    case RuntimePhase::Fault:
      return "fault";
  }

  return "unknown";
}

const char* RuntimeStatus::mocapSourceToString(MocapSource source) {
  switch (source) {
    case MocapSource::None:
      return "none";

    case MocapSource::Internal:
      return "internal";

    case MocapSource::External:
      return "external";
  }

  return "unknown";
}

std::string RuntimeStatus::toJson() const {
  const RuntimeSnapshot status = snapshot();

  // Basic hardware info
  nlohmann::json hardware_info = {
    {"robot", {
      {"enable", true},
      {"robot_id", status.robot_cfg.id},
      {"robot_type", status.robot_cfg.robot_type}
    }},

    {"hands", {
      {"enable", status.hand_cfg.hands_num > 0},
      {"hands_id", status.hand_cfg.hand_id},
      {"hands_type", status.hand_cfg.hands_type},
      {"hands_num", status.hand_cfg.hands_num},
      {"left_hand_num_dof", status.hand_cfg.left_hand_num_dof},
      {"right_hand_num_dof", status.hand_cfg.right_hand_num_dof}
    }},

    {"head_gimbal", {
      {"enable", cfg_->enable_head_gimbal_control},
      {"gimbal_id", status.gimbal_cfg.id},
      {"gimbal_type", status.gimbal_cfg.gimbal_type}
    }}
  };

  // Current runtime info
  nlohmann::json runtime_info = {
    {"mode", status.mode},
    {"phase", runtimePhaseToString(status.phase)},
    {"engine", status.inference_engine},
    {"device", status.device},
    {"precision", status.precision},
    {"avg_latency_ms", status.inference_latency_ms},
    {"current_task", status.current_task},
    {"normalize_hands_input", cfg_->normalize_hands_input},
    {"hands_order_reversed", cfg_->hands_order_reversed},

    {"active_mocap_source", mocapSourceToString(status.active_mocap_source)},
  };

  // mocap info
  nlohmann::json mocap_info = {
    {"mocap_msg_version", status.mocap_msg_version},
    {"bone_version", status.bone_version},

    {"external_mocap", {
      {"connected", status.external_mocap.connected},
      {"mocap_dds_topic", status.external_mocap.mocap_dds_topic},
      {"mocap_domain_id", status.external_mocap.domain_id}
    }},

    {"internal_mocap", {
      {"connected", status.internal_mocap.connected},
      {"mocap_dds_topic", status.internal_mocap.mocap_dds_topic},
      {"mocap_domain_id", status.internal_mocap.domain_id}
    }},
  };

  // combine
  nlohmann::json result = {
    {"hardware_info", hardware_info},
    {"runtime_info", runtime_info},
    {"mocap_info", mocap_info}
  };

  return result.dump();
}
