// runtime/runtime_status.cpp
#include "runtime/runtime_status.h"

namespace {

constexpr std::size_t kMocapV1PointCount = 15;
constexpr std::size_t kMocapV2PointCount = 23;
constexpr int64_t kMocapLiveTimeoutMs = 1000;

}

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
  snapshot_.internal_mocap.domain_id = cfg->local_mocap_domain_id;
  snapshot_.internal_mocap.mocap_dds_topic = cfg->mocap_local_topic;

  {
    std::lock_guard<std::mutex> external_lock(external_mocap_mutex_);
    external_mocap_frame_ = MocapFrameSnapshot{};
  }
  {
    std::lock_guard<std::mutex> internal_lock(internal_mocap_mutex_);
    internal_mocap_frame_ = MocapFrameSnapshot{};
  }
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

void RuntimeStatus::setRobotState(int state_code, const std::string& state_name) {
  std::lock_guard<std::mutex> lock(mutex_);
  snapshot_.robot_state_available = true;
  snapshot_.robot_strate_code = state_code;
  snapshot_.robot_state_name = state_name;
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

MocapFrameSnapshot RuntimeStatus::makeMocapFrame(const MocapUE_Msg& msg) {
  MocapFrameSnapshot frame;
  frame.available = true;
  frame.fps = msg.fps;
  frame.timestamp = msg.timestamp;
  frame.point_count = kMocapV1PointCount;
  frame.msg_version = "v1";
  frame.bone_version = "Cyborg15v1";
  frame.received_at = std::chrono::steady_clock::now();

  std::copy_n(msg.xyz, frame.point_count * 3, frame.xyz.begin());
  std::copy_n(msg.wxyz, frame.point_count * 4, frame.wxyz.begin());
  return frame;
}

MocapFrameSnapshot RuntimeStatus::makeMocapFrame(const MocapUE_MsgV2& msg) {
  MocapFrameSnapshot frame;
  frame.msg_version = "v2";
  frame.bone_version.assign(
      msg.bone_version,
      strnlen(msg.bone_version, sizeof(msg.bone_version)));

  if (frame.bone_version == "Cyborg15v1") {
    frame.point_count = kMocapV1PointCount;
  } else if (frame.bone_version == "Cyborg23v1") {
    frame.point_count = kMocapV2PointCount;
  } else {
    return frame;
  }

  frame.available = true;
  frame.fps = msg.fps;
  frame.timestamp = msg.timestamp;
  frame.received_at = std::chrono::steady_clock::now();

  std::copy_n(msg.xyz, frame.point_count * 3, frame.xyz.begin());
  std::copy_n(msg.wxyz, frame.point_count * 4, frame.wxyz.begin());
  return frame;
}

void RuntimeStatus::setExternalMocapFrame(const MocapUE_Msg& msg) {
  const MocapFrameSnapshot frame = makeMocapFrame(msg);
  std::lock_guard<std::mutex> lock(external_mocap_mutex_);
  external_mocap_frame_ = frame;
}

void RuntimeStatus::setExternalMocapFrame(const MocapUE_MsgV2& msg) {
  const MocapFrameSnapshot frame = makeMocapFrame(msg);
  if (!frame.available) return;

  std::lock_guard<std::mutex> lock(external_mocap_mutex_);
  external_mocap_frame_ = frame;
}

void RuntimeStatus::setInternalMocapFrame(const MocapUE_Msg& msg) {
  const MocapFrameSnapshot frame = makeMocapFrame(msg);
  std::lock_guard<std::mutex> lock(internal_mocap_mutex_);
  internal_mocap_frame_ = frame;
}

void RuntimeStatus::setInternalMocapFrame(const MocapUE_MsgV2& msg) {
  const MocapFrameSnapshot frame = makeMocapFrame(msg);
  if (!frame.available) return;

  std::lock_guard<std::mutex> lock(internal_mocap_mutex_);
  internal_mocap_frame_ = frame;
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

    case RuntimePhase::SwitchingDebugMode:
      return "Switching to Debug mode";

    case RuntimePhase::SendingZeroTorqueAndWaitingReadyPoseSignal:
      return "Waiting for ready pose signal";

    case RuntimePhase::MovingHandsToSafePose:
      return "Moving hands to safe pose";

    case RuntimePhase::MovingToReadyPose:
      return "Moving robot to ready pose";

    case RuntimePhase::WaitingStartSignal:
      return "Waiting for start signal";

    case RuntimePhase::PolicyRunning:
      return "Policy is running";

    case RuntimePhase::Stopping:
      return "Stopping";

    case RuntimePhase::Stopped:
      return "Stopped";

    case RuntimePhase::Fault:
      return "Fault";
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
  json hardware_info = {
    {"robot", {
      {"enable", true},
      {"robot_id", status.robot_cfg.id},
      {"robot_type", status.robot_cfg.robot_type},
      {
        "current_state", {
          {"available", status.robot_state_available},
          {"code", status.robot_strate_code},
          {"name", status.robot_state_name},
        }
      }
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
  json runtime_info = {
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
  json mocap_info = {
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
  json result = {
    {"hardware_info", hardware_info},
    {"runtime_info", runtime_info},
    {"mocap_info", mocap_info}
  };

  return result.dump();
}

json RuntimeStatus::mocapFrameToJson(
    const MocapFrameSnapshot& frame) {
  if (!frame.available) {
    return {
      {"available", false},
      {"live", false},
      {"age_ms", -1},
      {"points", json::array()}
    };
  }

  const int64_t age_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now() - frame.received_at).count();

  json points = json::array();
  for (std::size_t index = 0; index < frame.point_count; ++index) {
    const std::size_t xyz_index = index * 3;
    const std::size_t wxyz_index = index * 4;
    points.push_back({
      frame.xyz[xyz_index],
      frame.xyz[xyz_index + 1],
      frame.xyz[xyz_index + 2],
      frame.wxyz[wxyz_index],
      frame.wxyz[wxyz_index + 1],
      frame.wxyz[wxyz_index + 2],
      frame.wxyz[wxyz_index + 3]
    });
  }

  return {
    {"available", true},
    {"live", age_ms <= kMocapLiveTimeoutMs},
    {"age_ms", age_ms},
    {"msg_version", frame.msg_version},
    {"bone_version", frame.bone_version},
    {"fps", frame.fps},
    {"timestamp", frame.timestamp},
    {"point_count", frame.point_count},
    {"points", points}
  };
}

std::string RuntimeStatus::mocapFramesToJson() const {
  MocapFrameSnapshot external;
  MocapFrameSnapshot internal;

  {
    std::lock_guard<std::mutex> lock(external_mocap_mutex_);
    external = external_mocap_frame_;
  }
  {
    std::lock_guard<std::mutex> lock(internal_mocap_mutex_);
    internal = internal_mocap_frame_;
  }

  json result = {
    {"external", mocapFrameToJson(external)},
    {"internal", mocapFrameToJson(internal)}
  };
  return result.dump();
}

