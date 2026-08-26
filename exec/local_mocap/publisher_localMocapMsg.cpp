#include "config/BaseRobotConfig.h"
#include "hardware/listener.h"
#include "custom/robot/channel/channel_publisher.hpp"

// Robot LowState DDS: wireless_remote[40] -> Listener::updateGamepadFromLowState()
// - wlrobot_o1: wlrobot DDS + agile::msg::dds_::LowState_
// - all other supported robots: Unitree DDS + unitree_hg::msg::dds_::LowState_
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <wlrobot/robot/channel/channel_subscriber.hpp>
#include <wlrobot/idl/hg/LowState_.hpp>
#include "tasks/utils/mocap/MocapUEMsg.h"
#include "tasks/utils/mocap/MocapUEMsgV2.h"
#include "utility/cxxopts.hpp"
#include "utility/logger.h"
#include "utility/tools.h"

#include <utility/rapidjson/error/error.h>
#include <utility/rapidjson/istreamwrapper.h>
#include <utility/rapidjson/reader.h>

using namespace rapidjson;
namespace custom = alan::robot::channel;

std::shared_ptr<BaseRobotConfig> cfg = nullptr;
int frame_idx = 0;
std::atomic<bool> g_running(true);

void HandleSignal(int) { g_running.store(false); }

std::string PoseKeyFromRobotName(const std::string& robot_name) {
    if (robot_name == "unitree_g1") return "g1_29dof";
    if (robot_name == "wlrobot_o1") return "o1_29dof";
    if (robot_name == "engine_pm01") return "pm01_23dof";
    if (robot_name == "kepler_k2") return "k2_28dof";
    if (robot_name == "sber_green") return "green_27dof";
    return {};
}

constexpr std::size_t kPoseJointCount15 = 15;
constexpr std::size_t kPoseJointCount23 = 23;
constexpr std::size_t kMaxPoseJointCount = kPoseJointCount23;
constexpr std::array<std::size_t, kPoseJointCount15> kSelected15From23 = {
    0, 1, 2, 3, 4, 5, 6, 7, 8, 13, 14, 15, 17, 18, 19
};
constexpr std::size_t kPoseValuesPerJoint = 7;
constexpr std::size_t kRootJointIndex = 0;
constexpr std::size_t kRootXyzIndex = kRootJointIndex * 3;
constexpr std::size_t kRootWxyzIndex = kRootJointIndex * 4;
constexpr std::size_t kMaxMotionKeys = 9;
// Base actions (W/A/S/D/Q/E, etc.) press: idle -> first action frame
constexpr float kBasePressTransitionDurationSeconds = 0.0f;
constexpr float kBasePressTransitionFps = 50.0f;
constexpr int kBasePressTransitionFrameCount = int(kBasePressTransitionDurationSeconds * kBasePressTransitionFps);

// Base actions (W/A/S/D/Q/E, etc.) release: current action frame -> idle
constexpr float kBaseReleaseTransitionDurationSeconds = 0.2f;
constexpr float kBaseReleaseTransitionFps = 50.0f;
constexpr int kBaseReleaseTransitionFrameCount = int(kBaseReleaseTransitionDurationSeconds * kBaseReleaseTransitionFps);

// Motion start: idle -> first motion frame
constexpr float kMotionStartTransitionDurationSeconds = 0.4f;
constexpr float kMotionStartTransitionFps = 50.0f;
constexpr int kMotionStartTransitionFrameCount = int(kMotionStartTransitionDurationSeconds * kMotionStartTransitionFps);

// Motion normal completion or interruption: current/final motion frame -> idle
constexpr float kMotionEndTransitionDurationSeconds = 0.4f;
constexpr float kMotionEndTransitionFps = 50.0f;
constexpr int kMotionEndTransitionFrameCount = int(kMotionEndTransitionDurationSeconds * kMotionEndTransitionFps);

using Vec3 = std::array<float, 3>;
using Quat = std::array<float, 4>;  // w, x, y, z

enum class PublishMode { Legacy15, V2_15, V2_23 };

const char* PublishModeName(PublishMode mode) {
    switch (mode) {
        case PublishMode::Legacy15: return "msgV1_15";
        case PublishMode::V2_15: return "msgV2_15";
        case PublishMode::V2_23: return "msgV2_23";
        default: return "msgV1_15";
    }
}

std::size_t PublishModePointCount(PublishMode mode) {
    return mode == PublishMode::V2_23 ? kPoseJointCount23 : kPoseJointCount15;
}

bool ParsePublishMode(const std::string& value, PublishMode* mode) {
    if (!mode) return false;
    if (value == "msgV1_15") { *mode = PublishMode::Legacy15; return true; }
    if (value == "msgV2_15") { *mode = PublishMode::V2_15; return true; }
    if (value == "msgV2_23") { *mode = PublishMode::V2_23; return true; }
    return false;
}

struct PoseFrame {
    float fps = 50.0f;
    int64_t timestamp = 0;
    std::size_t point_count = kPoseJointCount15;
    std::array<float, kMaxPoseJointCount * 3> xyz{};
    std::array<float, kMaxPoseJointCount * 4> wxyz{};
};

enum class MotionCommand { None, Forward, Backward, Left, Right, LeftRotate, RightRotate, Motion };
enum class ControlSource { None, TerminalKeyboard, ListenerGamepad, Web };

const char* ControlSourceName(ControlSource source) {
    switch (source) {
        case ControlSource::TerminalKeyboard: return "terminal-keyboard";
        case ControlSource::ListenerGamepad: return "listener-gamepad";
        case ControlSource::Web: return "web";
        case ControlSource::None:
        default: return "none";
    }
}

const char* CommandName(MotionCommand command) {
    switch (command) {
        case MotionCommand::Forward: return "forward";
        case MotionCommand::Backward: return "back";
        case MotionCommand::Left: return "left";
        case MotionCommand::Right: return "right";
        case MotionCommand::LeftRotate: return "left_rotat";
        case MotionCommand::RightRotate: return "right_rotat";
        case MotionCommand::Motion: return "motion";
        case MotionCommand::None:
        default: return "idle";
    }
}

bool IsOneShotCommand(MotionCommand command) {
    return command == MotionCommand::Motion;
}

bool ShouldUpdateMaintainedRootYaw(MotionCommand command) {
    return command == MotionCommand::LeftRotate || command == MotionCommand::RightRotate || command == MotionCommand::Motion;
}

bool IsBaseTranslationCommand(MotionCommand command) {
    return command == MotionCommand::Forward || command == MotionCommand::Backward ||
           command == MotionCommand::Left || command == MotionCommand::Right;
}

struct MotionClip {
    MotionClip(const std::string& name_, const std::string& relative_path_) : name(name_), relative_path(relative_path_) {}
    std::string name;
    std::string relative_path;
    float fps = 50.0f;
    std::vector<PoseFrame> frames;
};

bool StartsWith(const std::string& value, const std::string& prefix) {
    return value.size() >= prefix.size() && value.compare(0, prefix.size(), prefix) == 0;
}

bool EndsWith(const std::string& value, const std::string& suffix) {
    return value.size() >= suffix.size() && value.compare(value.size() - suffix.size(), suffix.size(), suffix) == 0;
}

std::string JoinPath(const std::string& directory, const std::string& filename) {
    if (directory.empty()) return filename;
    if (directory.back() == '/') return directory + filename;
    return directory + "/" + filename;
}

bool IsRegularFile(const std::string& path) {
    struct stat file_stat {};
    return stat(path.c_str(), &file_stat) == 0 && S_ISREG(file_stat.st_mode);
}

// Natural ordering keeps motion2.json before motion10.json while still supporting
// arbitrary names such as motion_wave.json.
bool NaturalFilenameLess(const std::string& lhs, const std::string& rhs) {
    std::size_t lhs_index = 0;
    std::size_t rhs_index = 0;

    while (lhs_index < lhs.size() && rhs_index < rhs.size()) {
        const unsigned char lhs_char = static_cast<unsigned char>(lhs[lhs_index]);
        const unsigned char rhs_char = static_cast<unsigned char>(rhs[rhs_index]);

        if (std::isdigit(lhs_char) && std::isdigit(rhs_char)) {
            const std::size_t lhs_run_begin = lhs_index;
            const std::size_t rhs_run_begin = rhs_index;

            while (lhs_index < lhs.size() && std::isdigit(static_cast<unsigned char>(lhs[lhs_index]))) { ++lhs_index; }
            while (rhs_index < rhs.size() && std::isdigit(static_cast<unsigned char>(rhs[rhs_index]))) { ++rhs_index; }

            std::size_t lhs_significant = lhs_run_begin;
            std::size_t rhs_significant = rhs_run_begin;
            while (lhs_significant < lhs_index && lhs[lhs_significant] == '0') { ++lhs_significant; }
            while (rhs_significant < rhs_index && rhs[rhs_significant] == '0') { ++rhs_significant; }

            const std::size_t lhs_digits = lhs_index - lhs_significant;
            const std::size_t rhs_digits = rhs_index - rhs_significant;
            if (lhs_digits != rhs_digits) return lhs_digits < rhs_digits;

            const int number_compare = lhs.compare( lhs_significant, lhs_digits, rhs, rhs_significant, rhs_digits);
            if (number_compare != 0) return number_compare < 0;

            const std::size_t lhs_run_length = lhs_index - lhs_run_begin;
            const std::size_t rhs_run_length = rhs_index - rhs_run_begin;
            if (lhs_run_length != rhs_run_length) { return lhs_run_length < rhs_run_length; }
            continue;
        }

        const unsigned char lhs_lower = static_cast<unsigned char>(std::tolower(lhs_char));
        const unsigned char rhs_lower = static_cast<unsigned char>(std::tolower(rhs_char));
        if (lhs_lower != rhs_lower) return lhs_lower < rhs_lower;

        ++lhs_index;
        ++rhs_index;
    }

    if (lhs.size() != rhs.size()) return lhs.size() < rhs.size();
    return lhs < rhs;
}

std::vector<MotionClip> DiscoverMotionClipCandidates( const std::string& relative_directory, bool use_23_files) {
    std::vector<std::string> filenames;
    const std::string absolute_directory = getPath(relative_directory);

    DIR* directory = opendir(absolute_directory.c_str());
    if (directory == nullptr) {
        FRC_ERROR("[Motion] Cannot open directory " << absolute_directory << ": " << std::strerror(errno));
        return {};
    }

    const std::string motion_prefix = use_23_files ? "motion23" : "motion15";

    while (dirent* entry = readdir(directory)) {
        const std::string filename(entry->d_name);
        if (filename == "." || filename == "..") continue;
        if (!StartsWith(filename, motion_prefix) || !EndsWith(filename, ".json")) {
            continue;
        }

        const std::string absolute_path = JoinPath(absolute_directory, filename);
        if (!IsRegularFile(absolute_path)) continue;
        filenames.push_back(filename);
    }
    closedir(directory);

    std::sort(filenames.begin(), filenames.end(), NaturalFilenameLess);

    std::vector<MotionClip> candidates;
    candidates.reserve(filenames.size());
    for (const std::string& filename : filenames) {
        const std::string clip_name = filename.substr(0, filename.size() - std::string(".json").size());
        candidates.emplace_back( clip_name, JoinPath(relative_directory, filename));
    }
    return candidates;
}

struct MotionFileSaxHandler : public BaseReaderHandler<UTF8<>, MotionFileSaxHandler> {
    MotionFileSaxHandler(MotionClip* clip_, const std::string& pose_key_, std::size_t joint_count_) : clip(clip_), pose_key(pose_key_), joint_count(joint_count_) { frame_values.reserve(joint_count * kPoseValuesPerJoint); }

    bool Key(const char* str, SizeType len, bool) {
        current_key.assign(str, len);
        return true;
    }

    bool StartObject() {
        ++object_depth;
        if (current_key == pose_key && target_object_depth < 0) target_object_depth = object_depth;
        return true;
    }

    bool EndObject(SizeType) {
        if (target_object_depth >= 0 && object_depth == target_object_depth) {
            target_object_depth = -1;
            poses_array_depth = -1;
            in_frame_array = false;
            frame_values.clear();
        }
        --object_depth;
        return true;
    }

    bool StartArray() {
        ++array_depth;
        if (target_object_depth >= 0 && current_key == "poses" && poses_array_depth < 0) {
            poses_array_depth = array_depth;
            found_target_poses = true;
            return true;
        }
        if (poses_array_depth >= 0 && array_depth == poses_array_depth + 1) {
            in_frame_array = true;
            frame_values.clear();
        }
        return true;
    }

    bool EndArray(SizeType) {
        if (in_frame_array && poses_array_depth >= 0 && array_depth == poses_array_depth + 1) {
            if (!BuildFrame()) return false;
            in_frame_array = false;
            frame_values.clear();
        } else if (poses_array_depth >= 0 && array_depth == poses_array_depth) {
            poses_array_depth = -1;
        }
        --array_depth;
        return true;
    }

    bool Double(double value) { return HandleNumber(value); }
    bool Int(int value) { return HandleNumber(static_cast<double>(value)); }
    bool Uint(unsigned value) { return HandleNumber(static_cast<double>(value)); }
    bool Int64(int64_t value) { return HandleNumber(static_cast<double>(value)); }
    bool Uint64(uint64_t value) { return HandleNumber(static_cast<double>(value)); }

    bool IsValid() const { return valid; }
    bool FoundTargetPoses() const { return found_target_poses; }
    const std::string& ErrorMessage() const { return error_message; }

private:
    bool HandleNumber(double value) {
        if (!in_frame_array && current_key == "mocap framrate") {
            clip->fps = static_cast<float>(value);
            if (clip->fps <= 0.0f) clip->fps = 50.0f;
            return true;
        }
        if (in_frame_array) frame_values.push_back(static_cast<float>(value));
        return true;
    }

    bool BuildFrame() {
        const std::size_t expected_value_count = joint_count * kPoseValuesPerJoint;
        if (frame_values.size() != expected_value_count) {
            valid = false;
            error_message = "invalid " + pose_key + " frame size: expected " + std::to_string(expected_value_count) + " values (" + std::to_string(joint_count) + " groups x 7), got " + std::to_string(frame_values.size());
            return false;
        }
        if (joint_count == 0 || joint_count > kMaxPoseJointCount) {
            valid = false;
            error_message = "unsupported joint count: " + std::to_string(joint_count);
            return false;
        }

        PoseFrame message{};
        message.point_count = joint_count;

        for (std::size_t joint = 0; joint < joint_count; ++joint) {
            const std::size_t source = joint * kPoseValuesPerJoint;
            const std::size_t xyz_destination = joint * 3;
            const std::size_t wxyz_destination = joint * 4;
            message.xyz[xyz_destination] = frame_values[source];
            message.xyz[xyz_destination + 1] = frame_values[source + 1];
            message.xyz[xyz_destination + 2] = frame_values[source + 2];
            message.wxyz[wxyz_destination] = frame_values[source + 3];
            message.wxyz[wxyz_destination + 1] = frame_values[source + 4];
            message.wxyz[wxyz_destination + 2] = frame_values[source + 5];
            message.wxyz[wxyz_destination + 3] = frame_values[source + 6];
        }

        message.timestamp = 0;
        message.fps = clip->fps;
        clip->frames.push_back(message);
        return true;
    }

    MotionClip* clip = nullptr;
    std::string pose_key;
    std::size_t joint_count = kPoseJointCount15;
    std::string current_key;
    int object_depth = 0;
    int array_depth = 0;
    int target_object_depth = -1;
    int poses_array_depth = -1;
    bool in_frame_array = false;
    bool found_target_poses = false;
    bool valid = true;
    std::string error_message;
    std::vector<float> frame_values;
};

bool LoadMotionClip(MotionClip& clip, const std::string& pose_key, std::size_t joint_count) {
    clip.frames.clear();
    clip.fps = 50.0f;

    const std::string absolute_path = getPath(clip.relative_path);
    std::ifstream input(absolute_path);
    if (!input.is_open()) {
        FRC_ERROR("[Load] Failed to open " << absolute_path);
        return false;
    }

    IStreamWrapper stream(input);
    Reader reader;
    MotionFileSaxHandler handler(&clip, pose_key, joint_count);
    const ParseResult result = reader.Parse(stream, handler);

    if (!result) {
        FRC_ERROR("[Load] Parse failed for " << clip.relative_path << ", code = " << static_cast<int>(result.Code()) << ", offset = " << result.Offset() << (handler.ErrorMessage().empty() ? "" : ", detail = ") << handler.ErrorMessage());
        return false;
    }

    if (!handler.IsValid()) {
        FRC_ERROR("[Load] Invalid motion file " << clip.relative_path << ": " << handler.ErrorMessage());
        return false;
    }
    if (!handler.FoundTargetPoses()) {
        FRC_ERROR("[Load] " << pose_key << ".poses was not found in " << clip.relative_path);
        return false;
    }
    if (clip.frames.empty()) {
        FRC_ERROR("[Load] No " << pose_key << " frames in " << clip.relative_path);
        return false;
    }

    FRC_INFO("[Load] " << clip.name << ": " << clip.frames.size() << " frames, fps = " << clip.fps << ", pose key = " << pose_key << ", file = " << clip.relative_path);
    return true;
}

bool LoadOptionalMotionClip(MotionClip& clip, const std::string& pose_key, std::size_t joint_count) {
    const std::string absolute_path = getPath(clip.relative_path);
    std::ifstream input(absolute_path);
    if (!input.is_open()) {
        clip.frames.clear();
        FRC_WARN("[Load] Optional clip not found; disabling key for " << clip.name << ": " << clip.relative_path);
        return false;
    }
    input.close();

    if (!LoadMotionClip(clip, pose_key, joint_count)) {
        clip.frames.clear();
        FRC_WARN("[Load] Optional clip is invalid; disabling key for " << clip.name << ": " << clip.relative_path);
        return false;
    }
    return true;
}

std::vector<MotionClip> LoadMotionClips( const std::string& relative_directory, const std::string& pose_key, std::size_t joint_count, bool use_23_files) {
    std::vector<MotionClip> candidates = DiscoverMotionClipCandidates(relative_directory, use_23_files);
    const std::size_t discovered_count = candidates.size();

    std::vector<MotionClip> motions;
    motions.reserve(std::min(discovered_count, kMaxMotionKeys));

    std::size_t ignored_candidate_count = 0;
    for (MotionClip& candidate : candidates) {
        if (motions.size() >= kMaxMotionKeys) {
            ++ignored_candidate_count;
            continue;
        }
        if (!LoadOptionalMotionClip(candidate, pose_key, joint_count)) continue;
        motions.emplace_back(std::move(candidate));
    }

    if (motions.empty()) {
        FRC_WARN("[Motion] Discovered " << discovered_count << " motion*.json file(s); no valid motion clip was loaded");
    } else {
        FRC_SUCCESS("[Motion] Discovered " << discovered_count << " motion*.json file(s); mapped " << motions.size() << " valid clip(s) to number keys 1-" << motions.size());
    }

    if (ignored_candidate_count > 0) {
        FRC_WARN("[Motion] " << ignored_candidate_count << " additional motion file(s) were not loaded because only keys 1-9 are available.");
    }
    return motions;
}

std::chrono::steady_clock::duration FramePeriod(float fps) {
    if (fps <= 0.0f) fps = 50.0f;
    return std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(1.0 / static_cast<double>(fps)));
}

Vec3 RootXyz(const PoseFrame& frame) {
    return {frame.xyz[kRootXyzIndex], frame.xyz[kRootXyzIndex + 1], frame.xyz[kRootXyzIndex + 2]};
}

Quat RootWxyz(const PoseFrame& frame) {
    return { frame.wxyz[kRootWxyzIndex], frame.wxyz[kRootWxyzIndex + 1], frame.wxyz[kRootWxyzIndex + 2], frame.wxyz[kRootWxyzIndex + 3] };
}

Quat NormalizeQuaternion(const Quat& q) {
    const double norm_squared = static_cast<double>(q[0]) * q[0] + static_cast<double>(q[1]) * q[1] + static_cast<double>(q[2]) * q[2] + static_cast<double>(q[3]) * q[3];
    if (norm_squared <= 1.0e-12) return {1.0f, 0.0f, 0.0f, 0.0f};

    const float inverse_norm = static_cast<float>(1.0 / std::sqrt(norm_squared));
    return { q[0] * inverse_norm, q[1] * inverse_norm, q[2] * inverse_norm, q[3] * inverse_norm };
}

Quat MultiplyQuaternion(const Quat& lhs, const Quat& rhs) {
    return NormalizeQuaternion({ lhs[0] * rhs[0] - lhs[1] * rhs[1] - lhs[2] * rhs[2] - lhs[3] * rhs[3], lhs[0] * rhs[1] + lhs[1] * rhs[0] + lhs[2] * rhs[3] - lhs[3] * rhs[2], lhs[0] * rhs[2] - lhs[1] * rhs[3] + lhs[2] * rhs[0] + lhs[3] * rhs[1], lhs[0] * rhs[3] + lhs[1] * rhs[2] - lhs[2] * rhs[1] + lhs[3] * rhs[0] });
}

Quat SlerpQuaternion(const Quat& from_value, const Quat& to_value, float alpha) {
    Quat from = NormalizeQuaternion(from_value);
    Quat to = NormalizeQuaternion(to_value);
    float dot = from[0] * to[0] + from[1] * to[1] + from[2] * to[2] + from[3] * to[3];
    if (dot < 0.0f) {
        dot = -dot;
        for (float& value : to) value = -value;
    }
    dot = std::max(-1.0f, std::min(1.0f, dot));
    if (dot > 0.9995f) return NormalizeQuaternion({from[0] + alpha * (to[0] - from[0]), from[1] + alpha * (to[1] - from[1]), from[2] + alpha * (to[2] - from[2]), from[3] + alpha * (to[3] - from[3])});
    const float theta = std::acos(dot);
    const float sin_theta = std::sin(theta);
    if (std::abs(sin_theta) < 1.0e-6f) return from;
    const float from_weight = std::sin((1.0f - alpha) * theta) / sin_theta;
    const float to_weight = std::sin(alpha * theta) / sin_theta;
    return NormalizeQuaternion({from_weight * from[0] + to_weight * to[0], from_weight * from[1] + to_weight * to[1], from_weight * from[2] + to_weight * to[2], from_weight * from[3] + to_weight * to[3]});
}

PoseFrame InterpolateMocapFrame(const PoseFrame& from, const PoseFrame& to, float alpha) {
    alpha = std::max(0.0f, std::min(1.0f, alpha));
    PoseFrame result = to;
    const std::size_t joint_count = std::min(from.point_count, to.point_count);
    result.point_count = joint_count;
    for (std::size_t i = 0; i < joint_count * 3; ++i) result.xyz[i] = from.xyz[i] + (to.xyz[i] - from.xyz[i]) * alpha;
    for (std::size_t joint = 0; joint < joint_count; ++joint) {
        const std::size_t offset = joint * 4;
        const Quat interpolated = SlerpQuaternion({from.wxyz[offset], from.wxyz[offset + 1], from.wxyz[offset + 2], from.wxyz[offset + 3]}, {to.wxyz[offset], to.wxyz[offset + 1], to.wxyz[offset + 2], to.wxyz[offset + 3]}, alpha);
        result.wxyz[offset] = interpolated[0];
        result.wxyz[offset + 1] = interpolated[1];
        result.wxyz[offset + 2] = interpolated[2];
        result.wxyz[offset + 3] = interpolated[3];
    }
    result.timestamp = 0;
    return result;
}

float NormalizeAngle(float angle) {
    constexpr float kPi = 3.14159265358979323846f;
    constexpr float kTwoPi = 2.0f * kPi;
    angle = std::fmod(angle + kPi, kTwoPi);
    if (angle < 0.0f) angle += kTwoPi;
    return angle - kPi;
}

// Mocap/UE coordinates are X-forward, Y-right, Z-up. The robot frame used
// for root accumulation is X-forward, Y-left, Z-up. This reflection is its
// own inverse and is used for both positions and orientations.
Vec3 MocapPositionToRobot(const Vec3& value, const std::string& robot_name) {
    (void)robot_name;
    return {value[0], -value[1], value[2]};
}

Vec3 RobotPositionToMocap(const Vec3& value, const std::string& robot_name) {
    (void)robot_name;
    return {value[0], -value[1], value[2]};
}

Quat MocapQuaternionToRobot(const Quat& value, const std::string& robot_name) {
    (void)robot_name;
    const Quat q = NormalizeQuaternion(value);
    return NormalizeQuaternion({q[0], -q[1], q[2], -q[3]});
}

Quat RobotQuaternionToMocap(const Quat& value, const std::string& robot_name) {
    (void)robot_name;
    const Quat q = NormalizeQuaternion(value);
    return NormalizeQuaternion({q[0], -q[1], q[2], -q[3]});
}

float YawFromRobotQuaternion(const Quat& value) {
    const Quat q = NormalizeQuaternion(value);
    const float sin_yaw = 2.0f * (q[0] * q[3] + q[1] * q[2]);
    const float cos_yaw = 1.0f - 2.0f * (q[2] * q[2] + q[3] * q[3]);
    return NormalizeAngle(std::atan2(sin_yaw, cos_yaw));
}

float RobotYawFromMocapQuaternion(const Quat& value, const std::string& robot_name) {
    return YawFromRobotQuaternion(MocapQuaternionToRobot(value, robot_name));
}

Quat RobotYawQuaternion(float robot_yaw) {
    const float half_yaw = 0.5f * NormalizeAngle(robot_yaw);
    return {std::cos(half_yaw), 0.0f, 0.0f, std::sin(half_yaw)};
}

Vec3 RotateRobotVectorByYaw(const Vec3& value, float robot_yaw) {
    const float cosine = std::cos(robot_yaw);
    const float sine = std::sin(robot_yaw);
    return { cosine * value[0] - sine * value[1], sine * value[0] + cosine * value[1], value[2] };
}

struct RootPlacement {
    Vec3 target_root_xyz{};
    Vec3 clip_first_root_xyz{};
    float target_root_robot_yaw = 0.0f;
    float global_robot_yaw_delta = 0.0f;
    bool allow_clip_to_update_root_yaw = false;
};

RootPlacement BuildRootPlacement( const Vec3& saved_root_xyz, float maintained_root_robot_yaw, const PoseFrame& first_frame, const std::string& robot_name, bool allow_clip_to_update_root_yaw) {
    RootPlacement placement;
    placement.target_root_xyz = saved_root_xyz;
    placement.clip_first_root_xyz = RootXyz(first_frame);
    placement.target_root_robot_yaw = maintained_root_robot_yaw;
    const float first_root_robot_yaw = RobotYawFromMocapQuaternion(RootWxyz(first_frame), robot_name);
    placement.global_robot_yaw_delta = NormalizeAngle(maintained_root_robot_yaw - first_root_robot_yaw);
    placement.allow_clip_to_update_root_yaw = allow_clip_to_update_root_yaw;
    return placement;
}

void ApplyRootPlacementToAllJoints( PoseFrame& message, const RootPlacement& placement, const std::string& robot_name) {
    const Vec3 target_root_robot = MocapPositionToRobot(placement.target_root_xyz, robot_name);
    const Vec3 first_root_robot = MocapPositionToRobot(placement.clip_first_root_xyz, robot_name);
    const Quat global_yaw_delta_robot = RobotYawQuaternion(placement.global_robot_yaw_delta);

    for (std::size_t joint = 0; joint < message.point_count; ++joint) {
        const std::size_t xyz = joint * 3;
        const Vec3 original_position_mocap = { message.xyz[xyz], message.xyz[xyz + 1], message.xyz[xyz + 2] };
        const Vec3 original_position_robot = MocapPositionToRobot(original_position_mocap, robot_name);
        const Vec3 relative_to_first_root_robot = { original_position_robot[0] - first_root_robot[0], original_position_robot[1] - first_root_robot[1], original_position_robot[2] - first_root_robot[2] };
        const Vec3 rotated_relative_robot = RotateRobotVectorByYaw( relative_to_first_root_robot, placement.global_robot_yaw_delta);
        const Vec3 output_position_robot = { target_root_robot[0] + rotated_relative_robot[0], target_root_robot[1] + rotated_relative_robot[1], target_root_robot[2] + rotated_relative_robot[2] };
        const Vec3 output_position_mocap = RobotPositionToMocap(output_position_robot, robot_name);
        message.xyz[xyz] = output_position_mocap[0];
        message.xyz[xyz + 1] = output_position_mocap[1];
        message.xyz[xyz + 2] = output_position_mocap[2];

        const std::size_t wxyz = joint * 4;
        const Quat original_orientation = { message.wxyz[wxyz], message.wxyz[wxyz + 1], message.wxyz[wxyz + 2], message.wxyz[wxyz + 3] };
        const Quat original_orientation_robot = MocapQuaternionToRobot(original_orientation, robot_name);

        Quat orientation_yaw_delta_robot = global_yaw_delta_robot;
        if (joint == kRootJointIndex && !placement.allow_clip_to_update_root_yaw) {
            // W/A/S/D and idle may use the maintained heading, but their source
            // animation is not allowed to alter it. Cancel the current frame's
            // root yaw exactly, while preserving that frame's roll and pitch.
            const float current_frame_root_yaw = YawFromRobotQuaternion(original_orientation_robot);
            const float root_lock_delta = NormalizeAngle( placement.target_root_robot_yaw - current_frame_root_yaw);
            orientation_yaw_delta_robot = RobotYawQuaternion(root_lock_delta);
        }

        // Every pose is placed in the already maintained world heading. Only
        // Q/E and motion are permitted to let the root yaw evolve and later
        // write a new maintained heading back to the state.
        const Quat output_orientation_robot = MultiplyQuaternion( orientation_yaw_delta_robot, original_orientation_robot);
        const Quat output_orientation_mocap = RobotQuaternionToMocap(output_orientation_robot, robot_name);
        message.wxyz[wxyz] = output_orientation_mocap[0];
        message.wxyz[wxyz + 1] = output_orientation_mocap[1];
        message.wxyz[wxyz + 2] = output_orientation_mocap[2];
        message.wxyz[wxyz + 3] = output_orientation_mocap[3];
    }
}

const MotionClip* SelectClip( MotionCommand command, int active_motion_index, const MotionClip& forward, const MotionClip& backward, const MotionClip& left, const MotionClip& right, const MotionClip& left_rotate, const MotionClip& right_rotate, const std::vector<MotionClip>& motions) {
    switch (command) {
        case MotionCommand::Forward: return &forward;
        case MotionCommand::Backward: return &backward;
        case MotionCommand::Left: return &left;
        case MotionCommand::Right: return &right;
        case MotionCommand::LeftRotate: return &left_rotate;
        case MotionCommand::RightRotate: return &right_rotate;
        case MotionCommand::Motion: {
            if (active_motion_index < 0) return nullptr;
            const std::size_t index = static_cast<std::size_t>(active_motion_index);
            if (index >= motions.size() || motions[index].frames.empty()) {
                return nullptr;
            }
            return &motions[index];
        }
        case MotionCommand::None:
        default: return nullptr;
    }
}


class MotionPublisherController {
public:
    using StatusCallback = std::function<void()>;
    using MotionsChangedCallback = std::function<void()>;

    MotionPublisherController(const std::shared_ptr<BaseRobotConfig>& config, std::string pose_key, std::string topic_name, PublishMode publish_mode, bool use_23_for_15)
        : config_(config),
          pose_key_(std::move(pose_key)),
          topic_name_(std::move(topic_name)),
          publish_mode_(publish_mode),
          use_23_for_15_(use_23_for_15 && publish_mode != PublishMode::V2_23),
          output_joint_count_(PublishModePointCount(publish_mode)),
          source_joint_count_(use_23_for_15_ ? kPoseJointCount23 : output_joint_count_) {}

    bool Initialize() {
        if (!config_) {
            const std::string message = "[Controller] Initialization failed: robot configuration is null.";
            FRC_CRITICAL(message);
            return false;
        }

        ConfigureClipPaths();

        if (publish_mode_ == PublishMode::Legacy15) {
            publisher_v1_.reset(new custom::ChannelPublisher<MocapUE_Msg>(topic_name_.c_str(), &MocapUE_Msg_desc));
            publisher_v1_->InitChannel();
        } else {
            publisher_v2_.reset(new custom::ChannelPublisher<MocapUE_MsgV2>(topic_name_.c_str(), &MocapUE_MsgV2_desc));
            publisher_v2_->InitChannel();
        }

        bool load_ok = true;
        load_ok &= LoadMotionClip(idle_, pose_key_, source_joint_count_);
        load_ok &= LoadMotionClip(forward_, pose_key_, source_joint_count_);
        load_ok &= LoadMotionClip(forward_ready_, pose_key_, source_joint_count_);
        load_ok &= LoadMotionClip(backward_, pose_key_, source_joint_count_);
        load_ok &= LoadMotionClip(backward_ready_, pose_key_, source_joint_count_);
        load_ok &= LoadMotionClip(left_, pose_key_, source_joint_count_);
        load_ok &= LoadMotionClip(left_ready_, pose_key_, source_joint_count_);
        load_ok &= LoadMotionClip(right_, pose_key_, source_joint_count_);
        load_ok &= LoadMotionClip(right_ready_, pose_key_, source_joint_count_);
        load_ok &= LoadMotionClip(left_rotate_, pose_key_, source_joint_count_);
        load_ok &= LoadMotionClip(right_rotate_, pose_key_, source_joint_count_);
        if (!load_ok) {
            const std::string message = "[Controller] Initialization failed: one or more required motion files failed to load.";
            FRC_CRITICAL(message);
            return false;
        }

        motions_ = LoadMotionClips(MotionDirectory(), pose_key_, source_joint_count_, Use23PointSourceFiles());
        saved_root_xyz_ = RootXyz(idle_.frames.front());
        maintained_root_z_ = saved_root_xyz_[2];
        maintained_root_robot_yaw_ = RobotYawFromMocapQuaternion(RootWxyz(idle_.frames.front()), config_->robot_name);
        base_main_start_root_z_ = maintained_root_z_;
        last_published_root_xyz_ = saved_root_xyz_;
        last_published_root_robot_yaw_ = maintained_root_robot_yaw_;
        active_placement_ = BuildRootPlacement(saved_root_xyz_, maintained_root_robot_yaw_, idle_.frames.front(), config_->robot_name, false);
        last_published_frame_ = idle_.frames.front();
        ApplyRootPlacementToAllJoints(last_published_frame_, active_placement_, config_->robot_name);
        last_published_frame_.timestamp = timestamp_;
        last_published_frame_.fps = idle_.fps;

        initialized_ = true;
        {
            const std::string message = "[Controller] Connected to topic: " + topic_name_ + "; publish mode=" + PublishModeName(publish_mode_) + "; output point count=" + std::to_string(output_joint_count_) + "; source point count=" + std::to_string(source_joint_count_) + (use_23_for_15_ ? "; selecting 15 points from 23-point source" : "");
            FRC_SUCCESS(message);
        }
        {
            const std::string message = "[Controller] Robot: " + config_->robot_name + "; pose key: " + pose_key_;
            FRC_INFO(message);
        }
        {
            std::ostringstream stream;
            stream << "[Controller] Loaded " << motions_.size() << " valid motion*.json file(s), mapped to number keys 1-" << motions_.size() << ".";
            const std::string message = stream.str();
            if (motions_.empty()) FRC_WARN(message); else FRC_SUCCESS(message);
        }
        {
            const std::string message = "[Controller] Controller started and is continuously publishing the first frame of " + idle_.relative_path + "; base press/release and motion start/end use four independent transition parameter groups.";
            FRC_SUCCESS(message);
        }

        NotifyMotionsChanged();
        NotifyStatus();
        ScheduleNextFrame(0);
        return true;
    }

    void Poll() {
        if (!initialized_ || !publish_scheduled_) return;
        const auto now = Clock::now();
        if (now < next_publish_time_) return;
        publish_scheduled_ = false;
        PublishNextFrame();
    }

    void SetStatusCallback(StatusCallback callback) {
        status_callback_ = std::move(callback);
        NotifyStatus();
    }

    void SetMotionsChangedCallback(MotionsChangedCallback callback) {
        motions_changed_callback_ = std::move(callback);
        NotifyMotionsChanged();
    }

    bool StartHoldCommand(MotionCommand command, ControlSource source) {
        if (!initialized_ || source == ControlSource::None || command == MotionCommand::None || command == MotionCommand::Motion) return false;
        if (IsCommandRequested(command, source)) return true;
        return RequestAction(command, -1, source);
    }

    void StopHoldCommand(MotionCommand command, ControlSource source) {
        if (!initialized_ || source == ControlSource::None) return;
        if (pending_command_ == command && pending_source_ == source) {
            ClearPendingCommand();
            FRC_INFO("[Control] Canceled pending action before it started: source=" << ControlSourceName(source) << "; command=" << CommandName(command));
        }
        if (active_command_ == command && active_control_source_ == source && !IsOneShotCommand(active_command_)) {
            BeginReturnToIdle(source);
            return;
        }
        if (active_command_ != MotionCommand::None && active_control_source_ != source) {
            std::ostringstream stream;
            stream << "[Control] Ignoring stop request: source=" << ControlSourceName(source) << "; current control source=" << ControlSourceName(active_control_source_) << "; current action=" << ActiveClipNameString();
            const std::string message = stream.str();
            DBG_INFO(message);
        }
    }

    void PlayMotion(std::size_t index, ControlSource source) {
        if (!initialized_ || source == ControlSource::None) return;
        if (index >= motions_.size()) {
            std::ostringstream stream;
            stream << "[Control] Invalid motion request: source=" << ControlSourceName(source) << "; index=" << index << "; available count=" << motions_.size();
            const std::string message = stream.str();
            FRC_WARN(message);
            return;
        }
        RequestAction(MotionCommand::Motion, static_cast<int>(index), source);
    }

    void StopActiveMotion(ControlSource source) {
        if (!initialized_ || source == ControlSource::None) return;
        if (pending_command_ == MotionCommand::Motion && pending_source_ == source) ClearPendingCommand();
        if (active_command_ == MotionCommand::Motion) {
            BeginReturnToIdle(source);
            return;
        }
        const std::string message = std::string("[Control] Stop motion request: source=") + ControlSourceName(source) + "; no one-shot motion is currently playing";
        DBG_INFO(message);
    }

    void StopAll(ControlSource source = ControlSource::None) {
        if (!initialized_) return;
        ClearPendingCommand();
        if (active_command_ == MotionCommand::None) {
            if (source != ControlSource::None) {
                const std::string message = std::string("[Control] Stop all: source=") + ControlSourceName(source) + (transition_phase_ == TransitionPhase::ToIdle ? "; currently transitioning back to idle" : "; already idle");
                DBG_INFO(message);
            }
            return;
        }
        BeginReturnToIdle(source);
    }

    void ReloadMotions(ControlSource source = ControlSource::None) {
        if (!initialized_) return;
        StopAll(source);
        motions_ = LoadMotionClips(MotionDirectory(), pose_key_, source_joint_count_, Use23PointSourceFiles());
        std::ostringstream stream;
        stream << "[Control] Rescanned motions: source=" << (source == ControlSource::None ? "system" : ControlSourceName(source)) << "; loaded " << motions_.size() << " valid motion*.json file(s)";
        const std::string message = stream.str();
        if (motions_.empty()) FRC_WARN(message); else FRC_SUCCESS(message);
        NotifyMotionsChanged();
        NotifyStatus();
    }

    void Shutdown() {
        if (!initialized_) return;
        initialized_ = false;
        publish_scheduled_ = false;
        const std::string message = "[Controller] Publisher controller stopped.";
        FRC_INFO(message);
    }

    std::size_t MotionCount() const { return motions_.size(); }
    const MotionClip* MotionAt(std::size_t index) const { return index < motions_.size() ? &motions_[index] : nullptr; }
    MotionCommand ActiveCommand() const { return active_command_; }
    ControlSource ActiveControlSource() const { return active_control_source_; }
    int ActiveMotionIndex() const { return active_motion_index_; }
    int TotalPublishedFrames() const { return frame_idx; }
    int Timestamp() const { return timestamp_; }
    std::size_t CurrentFrameIndex() const { return motion_frame_index_; }
    const Vec3& PublishedRootXyz() const { return last_published_root_xyz_; }
    float PublishedRootYaw() const { return last_published_root_robot_yaw_; }
    const PoseFrame& PublishedFrame() const { return last_published_frame_; }
    const std::string& TopicName() const { return topic_name_; }
    const std::string& PoseKey() const { return pose_key_; }
    const std::string& RobotName() const { return config_->robot_name; }
    PublishMode GetPublishMode() const { return publish_mode_; }
    const char* PublishModeString() const { return PublishModeName(publish_mode_); }
    std::size_t PointCount() const { return output_joint_count_; }
    bool Uses23SourceFor15() const { return use_23_for_15_; }
    std::string ActiveClipName() const { return ActiveClipNameString(); }
    bool IsCommandRequested(MotionCommand command, ControlSource source) const { return (active_command_ == command && active_control_source_ == source) || (pending_command_ == command && pending_source_ == source); }

    std::size_t ActiveClipFrameCount() const {
        const MotionClip* clip = CurrentPlaybackClip();
        return clip ? clip->frames.size() : 1U;
    }

private:
    using Clock = std::chrono::steady_clock;
    enum class TransitionPhase { None, ToAction, ToIdle };

    const MotionClip* ClipFor(MotionCommand command, int motion_index) const {
        return SelectClip(command, motion_index, forward_, backward_, left_, right_, left_rotate_, right_rotate_, motions_);
    }

    const MotionClip* ReadyClipFor(MotionCommand command) const {
        switch (command) {
            case MotionCommand::Forward: return &forward_ready_;
            case MotionCommand::Backward: return &backward_ready_;
            case MotionCommand::Left: return &left_ready_;
            case MotionCommand::Right: return &right_ready_;
            default: return nullptr;
        }
    }

    const MotionClip* ActiveClip() const { return ClipFor(active_command_, active_motion_index_); }

    const MotionClip* CurrentPlaybackClip() const {
        if (playing_ready_) {
            const MotionClip* ready = ReadyClipFor(active_command_);
            if (ready != nullptr && !ready->frames.empty()) return ready;
        }
        return ActiveClip();
    }

    std::string ActiveClipNameString() const {
        const MotionClip* clip = CurrentPlaybackClip();
        return clip ? clip->name : std::string("idle");
    }

    void ClearPendingCommand() {
        pending_command_ = MotionCommand::None;
        pending_motion_index_ = -1;
        pending_source_ = ControlSource::None;
    }

    void SetPendingCommand(MotionCommand command, int motion_index, ControlSource source) {
        pending_command_ = command;
        pending_motion_index_ = command == MotionCommand::Motion ? motion_index : -1;
        pending_source_ = source;
    }

    bool RequestAction(MotionCommand command, int motion_index, ControlSource source) {
        const MotionClip* requested_clip = ClipFor(command, motion_index);
        if (requested_clip == nullptr || requested_clip->frames.empty()) {
            std::ostringstream stream;
            stream << "[Control] Requested action is unavailable: source=" << ControlSourceName(source) << "; command=" << CommandName(command) << "; staying/returning to idle";
            const std::string message = stream.str();
            FRC_ERROR(message);
            return false;
        }

        if (active_command_ == command && active_control_source_ == source && (command != MotionCommand::Motion || active_motion_index_ == motion_index)) return true;

        if (transition_phase_ == TransitionPhase::ToIdle) {
            SetPendingCommand(command, motion_index, source);
            FRC_INFO("[Control] Queued action until the current transition to idle completes: source=" << ControlSourceName(source) << "; command=" << CommandName(command));
            NotifyStatus();
            return true;
        }

        if (active_command_ != MotionCommand::None) {
            SetPendingCommand(command, motion_index, source);
            BeginReturnToIdle(source);
            return true;
        }

        return BeginActionTransition(command, motion_index, source);
    }

    bool BeginActionTransition(MotionCommand command, int motion_index, ControlSource source) {
        const MotionClip* main_clip = ClipFor(command, motion_index);
        if (main_clip == nullptr || main_clip->frames.empty()) return false;

        const MotionClip* entry_clip = main_clip;
        if (IsBaseTranslationCommand(command)) {
            const MotionClip* ready_clip = ReadyClipFor(command);
            if (ready_clip == nullptr || ready_clip->frames.empty()) {
                FRC_ERROR("[Control] Ready clip is unavailable for base command: command=" << CommandName(command));
                return false;
            }
            entry_clip = ready_clip;
        }

        saved_root_xyz_ = last_published_root_xyz_;
        // Root Z is a maintained world-state value for every action.  Never let
        // the previous clip's vertical offset become the next action's anchor.
        saved_root_xyz_[2] = maintained_root_z_;
        if (ShouldUpdateMaintainedRootYaw(last_published_command_)) maintained_root_robot_yaw_ = last_published_root_robot_yaw_;

        active_command_ = command;
        active_control_source_ = source;
        active_motion_index_ = command == MotionCommand::Motion ? motion_index : -1;
        playing_ready_ = IsBaseTranslationCommand(command);
        base_main_start_robot_yaw_ = maintained_root_robot_yaw_;
        base_main_start_root_z_ = maintained_root_z_;
        motion_frame_index_ = 0;

        // Ready clips and the four translation clips are allowed to express their
        // own relative root yaw.  Unlike Q/E and one-shot motions, however, that
        // yaw is temporary and is never committed to maintained_root_robot_yaw_.
        const bool allow_entry_clip_yaw = playing_ready_ || ShouldUpdateMaintainedRootYaw(active_command_);
        active_placement_ = BuildRootPlacement(saved_root_xyz_, maintained_root_robot_yaw_, entry_clip->frames.front(), config_->robot_name, allow_entry_clip_yaw);

        transition_from_ = last_published_frame_;
        transition_to_ = entry_clip->frames.front();
        ApplyRootPlacementToAllJoints(transition_to_, active_placement_, config_->robot_name);
        transition_phase_ = TransitionPhase::ToAction;
        transition_step_ = 0;
        if (command == MotionCommand::Motion) {
            transition_duration_seconds_ = kMotionStartTransitionDurationSeconds;
            transition_fps_ = kMotionStartTransitionFps;
            transition_frame_count_ = std::max(1, kMotionStartTransitionFrameCount);
        } else {
            transition_duration_seconds_ = kBasePressTransitionDurationSeconds;
            transition_fps_ = kBasePressTransitionFps;
            transition_frame_count_ = std::max(1, kBasePressTransitionFrameCount);
        }

        std::ostringstream stream;
        stream << std::fixed << std::setprecision(2)
               << "[Control] Starting action: source=" << ControlSourceName(active_control_source_)
               << "; command=" << CommandName(active_command_)
               << "; entry clip=" << entry_clip->name
               << (playing_ready_ ? "; then loop=" + main_clip->name : std::string())
               << "; FPS=" << entry_clip->fps
               << "; Frames=" << entry_clip->frames.size()
               << "; transition from idle to the first frame for " << transition_duration_seconds_
               << " s; transition FPS=" << transition_fps_
               << "; transition frames=" << transition_frame_count_;
        FRC_INFO(stream.str());

        NotifyStatus();
        ScheduleFromFps(transition_fps_);
        return true;
    }

    void BeginReturnToIdle(ControlSource source) {
        const MotionCommand previous_command = active_command_;
        const ControlSource previous_source = active_control_source_;
        const std::string previous_clip = ActiveClipNameString();

        saved_root_xyz_ = last_published_root_xyz_;
        // X/Y are committed from the action, but Z is never committed by
        // forward/back/left/right, rotations, or one-shot motions.
        saved_root_xyz_[2] = maintained_root_z_;
        if (ShouldUpdateMaintainedRootYaw(last_published_command_)) maintained_root_robot_yaw_ = last_published_root_robot_yaw_;

        const RootPlacement idle_placement = BuildRootPlacement(saved_root_xyz_, maintained_root_robot_yaw_, idle_.frames.front(), config_->robot_name, false);
        transition_from_ = last_published_frame_;
        transition_to_ = idle_.frames.front();
        ApplyRootPlacementToAllJoints(transition_to_, idle_placement, config_->robot_name);
        transition_phase_ = TransitionPhase::ToIdle;
        transition_step_ = 0;
        if (previous_command == MotionCommand::Motion) {
            transition_duration_seconds_ = kMotionEndTransitionDurationSeconds;
            transition_fps_ = kMotionEndTransitionFps;
            transition_frame_count_ = std::max(1, kMotionEndTransitionFrameCount);
        } else {
            transition_duration_seconds_ = kBaseReleaseTransitionDurationSeconds;
            transition_fps_ = kBaseReleaseTransitionFps;
            transition_frame_count_ = std::max(1, kBaseReleaseTransitionFrameCount);
        }

        active_command_ = MotionCommand::None;
        active_control_source_ = ControlSource::None;
        active_motion_index_ = -1;
        playing_ready_ = false;
        motion_frame_index_ = 0;

        std::ostringstream stream;
        stream << std::fixed << std::setprecision(3) << "[Control] Stopping/ending action: trigger source=" << (source == ControlSource::None ? "system" : ControlSourceName(source)) << "; previous source=" << ControlSourceName(previous_source) << "; previous action=" << previous_clip << "; transition from current frame back to idle for " << transition_duration_seconds_ << " s; transition FPS=" << transition_fps_ << "; transition frames=" << transition_frame_count_ << "; Root=(" << saved_root_xyz_[0] << ", " << saved_root_xyz_[1] << ", " << saved_root_xyz_[2] << "); MaintainedZ=" << maintained_root_z_ << "; Yaw=" << maintained_root_robot_yaw_;
        const std::string message = stream.str();
        FRC_INFO(message);

        NotifyStatus();
        ScheduleFromFps(transition_fps_);
    }

    void PublishTransitionFrame() {
        if (transition_phase_ == TransitionPhase::None) return;

        ++transition_step_;
        const float alpha = std::min(1.0f, static_cast<float>(transition_step_) / static_cast<float>(transition_frame_count_));
        const PoseFrame interpolated = InterpolateMocapFrame(transition_from_, transition_to_, alpha);
        PublishPreparedFrame(interpolated, transition_fps_);
        last_published_command_ = MotionCommand::None;
        NotifyStatus();

        if (transition_step_ < transition_frame_count_) {
            ScheduleFromFps(transition_fps_);
            return;
        }

        const TransitionPhase completed_phase = transition_phase_;
        transition_phase_ = TransitionPhase::None;
        transition_step_ = 0;

        if (completed_phase == TransitionPhase::ToAction) {
            const MotionClip* active_clip = CurrentPlaybackClip();
            if (active_clip == nullptr || active_clip->frames.empty()) {
                BeginReturnToIdle(ControlSource::None);
                return;
            }

            last_published_command_ = active_command_;
            if (active_clip->frames.size() > 1) {
                motion_frame_index_ = 1;
                ScheduleFromFps(active_clip->fps);
                return;
            }

            motion_frame_index_ = 0;
            if (IsOneShotCommand(active_command_)) {
                const std::string message = std::string("[Control] Motion has only one frame; entry transition is complete, starting transition back to idle: clip=") + active_clip->name;
                FRC_SUCCESS(message);
                BeginReturnToIdle(active_control_source_);
                return;
            }

            ScheduleFromFps(active_clip->fps);
            return;
        }

        saved_root_xyz_ = last_published_root_xyz_;
        last_published_command_ = MotionCommand::None;

        if (pending_command_ != MotionCommand::None) {
            const MotionCommand command = pending_command_;
            const int motion_index = pending_motion_index_;
            const ControlSource source = pending_source_;
            ClearPendingCommand();
            BeginActionTransition(command, motion_index, source);
            return;
        }

        ScheduleFromFps(idle_.fps);
    }

    void PublishNextFrame() {
        if (!initialized_ || !HasPublisher()) return;
        if (transition_phase_ != TransitionPhase::None) {
            PublishTransitionFrame();
            return;
        }

        const MotionClip* active_clip = CurrentPlaybackClip();
        if (active_clip == nullptr) {
            const RootPlacement idle_placement = BuildRootPlacement(saved_root_xyz_, maintained_root_robot_yaw_, idle_.frames.front(), config_->robot_name, false);
            PublishFrame(idle_.frames.front(), idle_.fps, idle_placement);
            last_published_command_ = MotionCommand::None;
            NotifyStatus();
            ScheduleFromFps(idle_.fps);
            return;
        }

        if (motion_frame_index_ >= active_clip->frames.size()) motion_frame_index_ = 0;
        PublishFrame(active_clip->frames[motion_frame_index_], active_clip->fps, active_placement_);
        last_published_command_ = active_command_;

        ++motion_frame_index_;
        if (motion_frame_index_ >= active_clip->frames.size()) {
            saved_root_xyz_ = last_published_root_xyz_;
            motion_frame_index_ = 0;

            if (playing_ready_) {
                // The ready clip runs exactly once.  Its final world yaw becomes
                // the world yaw of frame 0 of the looping translation clip.
                // maintained_root_robot_yaw_ intentionally remains the heading
                // from before ready started, so releasing W/A/S/D returns to it.
                base_main_start_robot_yaw_ = last_published_root_robot_yaw_;
                // Preserve the ready clip's final Z only as a temporary baseline
                // for the looping translation clip.  It is not committed to the
                // maintained world Z and will be restored on release.
                base_main_start_root_z_ = last_published_root_xyz_[2];
                playing_ready_ = false;

                const MotionClip* main_clip = ActiveClip();
                if (main_clip == nullptr || main_clip->frames.empty()) {
                    BeginReturnToIdle(active_control_source_);
                    return;
                }

                saved_root_xyz_[2] = base_main_start_root_z_;
                active_placement_ = BuildRootPlacement(
                    saved_root_xyz_,
                    base_main_start_robot_yaw_,
                    main_clip->frames.front(),
                    config_->robot_name,
                    true);

                FRC_INFO("[Control] Ready clip completed: command=" << CommandName(active_command_)
                         << "; ready final yaw=" << base_main_start_robot_yaw_
                         << "; starting loop clip=" << main_clip->name);
                NotifyStatus();
                ScheduleFromFps(main_clip->fps);
                return;
            }

            if (ShouldUpdateMaintainedRootYaw(active_command_)) {
                maintained_root_robot_yaw_ = last_published_root_robot_yaw_;
            }

            if (IsOneShotCommand(active_command_)) {
                const ControlSource source = active_control_source_;
                const std::string clip_name = active_clip->name;
                std::ostringstream stream;
                stream << "[Control] Motion playback completed: source=" << ControlSourceName(source) << "; clip=" << clip_name << "; transition from final frame back to idle for " << kMotionEndTransitionDurationSeconds << " s";
                const std::string message = stream.str();
                FRC_SUCCESS(message);
                BeginReturnToIdle(source);
                return;
            }

            if (IsBaseTranslationCommand(active_command_)) {
                // Every loop is placed with the same yaw and Z anchors captured
                // from the ready clip.  X/Y still accumulate normally, while root
                // Z cannot drift from one locomotion loop to the next.
                saved_root_xyz_[2] = base_main_start_root_z_;
                active_placement_ = BuildRootPlacement(
                    saved_root_xyz_,
                    base_main_start_robot_yaw_,
                    active_clip->frames.front(),
                    config_->robot_name,
                    true);
            } else {
                // Rotation loops also keep the pre-action world Z.  A clip may
                // contain vertical motion inside the loop, but that delta is not
                // accumulated into the next loop.
                saved_root_xyz_[2] = maintained_root_z_;
                active_placement_ = BuildRootPlacement(saved_root_xyz_, maintained_root_robot_yaw_, active_clip->frames.front(), config_->robot_name, ShouldUpdateMaintainedRootYaw(active_command_));
            }
        }

        NotifyStatus();
        ScheduleFromFps(active_clip->fps);
    }

    bool HasPublisher() const {
        return publish_mode_ == PublishMode::Legacy15 ? static_cast<bool>(publisher_v1_) : static_cast<bool>(publisher_v2_);
    }

    bool Use23PointSourceFiles() const {
        return publish_mode_ == PublishMode::V2_23 || use_23_for_15_;
    }

    std::string MotionDirectory() const {
        return JoinPath("resources/local_mocap_data", config_->robot_name);
    }

    void ConfigureClipPaths() {
        const std::string directory = MotionDirectory() + "/";
        if (Use23PointSourceFiles()) {
            idle_.relative_path = directory + "idle23.json";
            forward_.relative_path = directory + "forward23.json";
            forward_ready_.relative_path = directory + "forward_ready23.json";
            backward_.relative_path = directory + "back23.json";
            backward_ready_.relative_path = directory + "back_ready23.json";
            left_.relative_path = directory + "left23.json";
            left_ready_.relative_path = directory + "left_ready23.json";
            right_.relative_path = directory + "right23.json";
            right_ready_.relative_path = directory + "right_ready23.json";
            left_rotate_.relative_path = directory + "left_rotat23.json";
            right_rotate_.relative_path = directory + "right_rotat23.json";
        } else {
            idle_.relative_path = directory + "idle.json";
            forward_.relative_path = directory + "forward.json";
            forward_ready_.relative_path = directory + "forward_ready.json";
            backward_.relative_path = directory + "back.json";
            backward_ready_.relative_path = directory + "back_ready.json";
            left_.relative_path = directory + "left.json";
            left_ready_.relative_path = directory + "left_ready.json";
            right_.relative_path = directory + "right.json";
            right_ready_.relative_path = directory + "right_ready.json";
            left_rotate_.relative_path = directory + "left_rotat.json";
            right_rotate_.relative_path = directory + "right_rotat.json";
        }
    }

    void PublishPreparedFrame(PoseFrame message, float fps) {
        last_published_root_xyz_ = RootXyz(message);
        last_published_root_robot_yaw_ = RobotYawFromMocapQuaternion(RootWxyz(message), config_->robot_name);
        message.timestamp = ++timestamp_;
        message.fps = fps;
        last_published_frame_ = message;

        auto copy_joint = [&message](std::size_t source_joint, std::size_t destination_joint, float* xyz, float* wxyz) {
            if (source_joint >= message.point_count) return;
            const std::size_t source_xyz = source_joint * 3;
            const std::size_t destination_xyz = destination_joint * 3;
            xyz[destination_xyz] = message.xyz[source_xyz];
            xyz[destination_xyz + 1] = message.xyz[source_xyz + 1];
            xyz[destination_xyz + 2] = message.xyz[source_xyz + 2];

            const std::size_t source_wxyz = source_joint * 4;
            const std::size_t destination_wxyz = destination_joint * 4;
            wxyz[destination_wxyz] = message.wxyz[source_wxyz];
            wxyz[destination_wxyz + 1] = message.wxyz[source_wxyz + 1];
            wxyz[destination_wxyz + 2] = message.wxyz[source_wxyz + 2];
            wxyz[destination_wxyz + 3] = message.wxyz[source_wxyz + 3];
        };

        if (publish_mode_ == PublishMode::Legacy15) {
            MocapUE_Msg output{};
            output.fps = message.fps;
            output.timestamp = message.timestamp;

            if (use_23_for_15_) {
                for (std::size_t destination_joint = 0; destination_joint < kSelected15From23.size(); ++destination_joint) {
                    copy_joint(kSelected15From23[destination_joint], destination_joint, output.xyz, output.wxyz);
                }
            } else {
                const std::size_t point_count = std::min<std::size_t>(kPoseJointCount15, message.point_count);
                for (std::size_t i = 0; i < point_count * 3; ++i) output.xyz[i] = message.xyz[i];
                for (std::size_t i = 0; i < point_count * 4; ++i) output.wxyz[i] = message.wxyz[i];
            }
            publisher_v1_->Write(output);
        } else {
            MocapUE_MsgV2 output{};
            output.fps = message.fps;
            output.timestamp = message.timestamp;

            if (publish_mode_ == PublishMode::V2_15 && use_23_for_15_) {
                for (std::size_t destination_joint = 0; destination_joint < kSelected15From23.size(); ++destination_joint) {
                    copy_joint(kSelected15From23[destination_joint], destination_joint, output.xyz, output.wxyz);
                }
                std::strcpy(output.bone_version, "Cyborg15v1");
            } else {
                const std::size_t point_count = std::min<std::size_t>(output_joint_count_, message.point_count);
                for (std::size_t i = 0; i < point_count * 3; ++i) output.xyz[i] = message.xyz[i];
                for (std::size_t i = 0; i < point_count * 4; ++i) output.wxyz[i] = message.wxyz[i];
                if (publish_mode_ == PublishMode::V2_15) {
                    std::strcpy(output.bone_version, "Cyborg15v1");
                } else if (publish_mode_ == PublishMode::V2_23) {
                    std::strcpy(output.bone_version, "Cyborg23v1");
                }
            }
            publisher_v2_->Write(output);
        }
        ++frame_idx;
    }

    void PublishFrame(const PoseFrame& stored_frame, float fps, const RootPlacement& placement) {
        PoseFrame message = stored_frame;
        ApplyRootPlacementToAllJoints(message, placement, config_->robot_name);
        PublishPreparedFrame(message, fps);
    }

    void ScheduleFromFps(float fps) {
        if (fps <= 0.0f) fps = 50.0f;
        const int interval_ms = std::max(1, static_cast<int>(std::lround(1000.0 / fps)));
        ScheduleNextFrame(interval_ms);
    }

    void ScheduleNextFrame(int interval_ms) {
        if (!initialized_) return;
        publish_scheduled_ = true;
        next_publish_time_ = Clock::now() + std::chrono::milliseconds(std::max(0, interval_ms));
    }

    void NotifyStatus() { if (status_callback_) status_callback_(); }
    void NotifyMotionsChanged() { if (motions_changed_callback_) motions_changed_callback_(); }

    std::shared_ptr<BaseRobotConfig> config_;
    std::string pose_key_;
    std::string topic_name_;
    PublishMode publish_mode_ = PublishMode::Legacy15;
    bool use_23_for_15_ = false;
    std::size_t output_joint_count_ = kPoseJointCount15;
    std::size_t source_joint_count_ = kPoseJointCount15;
    std::unique_ptr<custom::ChannelPublisher<MocapUE_Msg>> publisher_v1_;
    std::unique_ptr<custom::ChannelPublisher<MocapUE_MsgV2>> publisher_v2_;

    MotionClip idle_{"idle", "resources/local_mocap_data/idle.json"};
    MotionClip forward_{"forward", "resources/local_mocap_data/forward.json"};
    MotionClip forward_ready_{"forward_ready", "resources/local_mocap_data/forward_ready.json"};
    MotionClip backward_{"back", "resources/local_mocap_data/back.json"};
    MotionClip backward_ready_{"back_ready", "resources/local_mocap_data/back_ready.json"};
    MotionClip left_{"left", "resources/local_mocap_data/left.json"};
    MotionClip left_ready_{"left_ready", "resources/local_mocap_data/left_ready.json"};
    MotionClip right_{"right", "resources/local_mocap_data/right.json"};
    MotionClip right_ready_{"right_ready", "resources/local_mocap_data/right_ready.json"};
    MotionClip left_rotate_{"left_rotat", "resources/local_mocap_data/left_rotat.json"};
    MotionClip right_rotate_{"right_rotat", "resources/local_mocap_data/right_rotat.json"};
    std::vector<MotionClip> motions_;

    bool initialized_ = false;
    bool publish_scheduled_ = false;
    Clock::time_point next_publish_time_{};
    int timestamp_ = 0;
    MotionCommand active_command_ = MotionCommand::None;
    ControlSource active_control_source_ = ControlSource::None;
    MotionCommand last_published_command_ = MotionCommand::None;
    int active_motion_index_ = -1;
    bool playing_ready_ = false;
    float base_main_start_robot_yaw_ = 0.0f;
    std::size_t motion_frame_index_ = 0;

    TransitionPhase transition_phase_ = TransitionPhase::None;
    int transition_step_ = 0;
    float transition_duration_seconds_ = 0.0f;
    float transition_fps_ = 50.0f;
    int transition_frame_count_ = 1;
    PoseFrame transition_from_{};
    PoseFrame transition_to_{};
    MotionCommand pending_command_ = MotionCommand::None;
    int pending_motion_index_ = -1;
    ControlSource pending_source_ = ControlSource::None;

    Vec3 saved_root_xyz_{};
    float maintained_root_z_ = 0.0f;
    float maintained_root_robot_yaw_ = 0.0f;
    float base_main_start_root_z_ = 0.0f;
    Vec3 last_published_root_xyz_{};
    float last_published_root_robot_yaw_ = 0.0f;
    PoseFrame last_published_frame_{};
    RootPlacement active_placement_{};

    StatusCallback status_callback_;
    MotionsChangedCallback motions_changed_callback_;
};

class LinuxKeyboardControl {
public:
    LinuxKeyboardControl( MotionPublisherController* controller, std::function<void()> quit_callback) : controller_(controller), quit_callback_(std::move(quit_callback)) {}

    ~LinuxKeyboardControl() { Stop(); }

    bool Start() {
        if (started_) return true;
        if (!isatty(STDIN_FILENO)) {
            const std::string message = "[TerminalKeyboard] stdin is not an interactive terminal; terminal keyboard control has been disabled automatically. " "Run the program directly from a real terminal.";
            FRC_WARN(message);
            return false;
        }

        if (tcgetattr(STDIN_FILENO, &original_termios_) != 0) {
            const std::string message = std::string("[TerminalKeyboard] Failed to read terminal attributes: ") + std::strerror(errno) + "; terminal keyboard control has been disabled automatically.";
            FRC_ERROR(message);
            return false;
        }

        original_flags_ = fcntl(STDIN_FILENO, F_GETFL, 0);
        if (original_flags_ < 0) {
            const std::string message = std::string("[TerminalKeyboard] Failed to read stdin flags: ") + std::strerror(errno) + "; terminal keyboard control has been disabled automatically.";
            FRC_ERROR(message);
            return false;
        }

        termios raw = original_termios_;
        raw.c_lflag &= static_cast<tcflag_t>(~(ICANON | ECHO));
        raw.c_cc[VMIN] = 1;
        raw.c_cc[VTIME] = 0;

        if (tcsetattr(STDIN_FILENO, TCSANOW, &raw) != 0) {
            const std::string message = std::string("[TerminalKeyboard] Failed to configure terminal no-echo mode: ") + std::strerror(errno) + "; terminal keyboard control has been disabled automatically.";
            FRC_ERROR(message);
            return false;
        }
        termios_changed_ = true;

        if (fcntl(STDIN_FILENO, F_SETFL, original_flags_ | O_NONBLOCK) != 0) {
            RestoreTerminal();
            const std::string message = std::string("[TerminalKeyboard] Failed to set stdin to non-blocking mode: ") + std::strerror(errno) + "; terminal keyboard control has been disabled automatically.";
            FRC_ERROR(message);
            return false;
        }

        started_ = true;
        {
            const std::string message = "[TerminalKeyboard] Focused-terminal stdin control enabled; keys are active only while this terminal has input focus.";
            FRC_SUCCESS(message);
        }
        {
            const std::string message = "[TerminalKeyboard] Terminal key echo disabled; W/A/S/D move, Q/E rotate, 1-9 play motions, 0 or Space stops, arrow keys also move, and Esc exits.";
            FRC_HIGHLIGHT(message);
        }
        return true;
    }

    void Poll() {
        if (!started_) return;

        ReadInput();
        if (!started_) return;

        const auto now = Clock::now();
        if (escape_pending_ && now >= escape_deadline_) {
            escape_pending_ = false;
            ProcessPendingEscape();
        }

        if (hold_pending_ && now >= hold_deadline_) {
            hold_pending_ = false;
            StopHeldCommand();
        }
    }

    void Stop() {
        const bool was_started = started_;

        if (active_hold_ != MotionCommand::None && controller_ && controller_->ActiveControlSource() == ControlSource::TerminalKeyboard) {
            controller_->StopHoldCommand( active_hold_, ControlSource::TerminalKeyboard);
        }

        active_hold_ = MotionCommand::None;
        hold_pending_ = false;
        escape_pending_ = false;
        last_key_time_ms_ = 0;
        RestoreTerminal();
        input_buffer_.clear();
        started_ = false;

        if (was_started && controller_) {
            const std::string message = "[TerminalKeyboard] Control disabled; terminal echo and input mode restored.";
            FRC_INFO(message);
        }
    }

private:
    using Clock = std::chrono::steady_clock;

    // A normal terminal does not provide true key-up events, so the existing approach is retained:
    // keep the initial press alive slightly longer, then use a shorter watchdog once key auto-repeat starts.
    static constexpr int kInitialHoldTimeoutMs = 650;
    static constexpr int kRepeatHoldTimeoutMs = 220;
    static constexpr int kRepeatDetectionMs = 350;

    static std::int64_t NowMs() {
        return std::chrono::duration_cast<std::chrono::milliseconds>( Clock::now().time_since_epoch()).count();
    }

    void RestoreTerminal() {
        if (original_flags_ >= 0) {
            fcntl(STDIN_FILENO, F_SETFL, original_flags_);
            original_flags_ = -1;
        }

        if (termios_changed_) {
            tcsetattr(STDIN_FILENO, TCSANOW, &original_termios_);
            termios_changed_ = false;
        }
    }

    void DisableAfterReadFailure(const std::string& reason) {
        const std::string message = "[TerminalKeyboard] " + reason + "; terminal keyboard control has been disabled automatically; other control sources remain active.";
        FRC_WARN(message);

        if (controller_->ActiveControlSource() == ControlSource::TerminalKeyboard) {
            controller_->StopAll(ControlSource::TerminalKeyboard);
        }
        Stop();
    }

    void ReadInput() {
        char bytes[128];

        while (started_) {
            const ssize_t count = read(STDIN_FILENO, bytes, sizeof(bytes));

            if (count > 0) {
                input_buffer_.append( bytes, static_cast<std::size_t>(count));
                ProcessInputBuffer();
                continue;
            }

            if (count < 0 && errno == EINTR) continue;
            if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
                return;
            }

            if (count == 0) return;

            DisableAfterReadFailure( std::string("stdin read failed: ") + std::strerror(errno));
            return;
        }
    }

    void ProcessInputBuffer() {
        while (!input_buffer_.empty()) {
            const unsigned char first = static_cast<unsigned char>(input_buffer_[0]);

            if (first != 0x1b) {
                input_buffer_.erase(0, 1);
                ProcessCharacter(static_cast<char>(first));
                continue;
            }

            // ANSI arrow keys: ESC [ A/B/C/D
            if (input_buffer_.size() >= 3 && input_buffer_[1] == '[') {
                const char code = input_buffer_[2];
                input_buffer_.erase(0, 3);
                escape_pending_ = false;

                if (code == 'A') {
                    StartOrRefreshHold(MotionCommand::Forward);
                } else if (code == 'B') {
                    StartOrRefreshHold(MotionCommand::Backward);
                } else if (code == 'C') {
                    StartOrRefreshHold(MotionCommand::Right);
                } else if (code == 'D') {
                    StartOrRefreshHold(MotionCommand::Left);
                }
                continue;
            }

            // If ESC is immediately followed by something other than '[', treat it as a standalone Esc,
            // then continue processing the remaining characters as normal input.
            if (input_buffer_.size() >= 2 && input_buffer_[1] != '[') {
                input_buffer_.erase(0, 1);
                escape_pending_ = false;
                RequestQuit();
                continue;
            }

            // This may be a standalone Esc or an incomplete arrow-key sequence.
            escape_pending_ = true;
            escape_deadline_ = Clock::now() + std::chrono::milliseconds(30);
            return;
        }
    }

    void ProcessPendingEscape() {
        if (!input_buffer_.empty() && static_cast<unsigned char>(input_buffer_[0]) == 0x1b) {
            input_buffer_.erase(0, 1);
            RequestQuit();
            ProcessInputBuffer();
        }
    }

    void ProcessCharacter(char value) {
        const char key = static_cast<char>( std::tolower(static_cast<unsigned char>(value)));

        if (key == 'w') {
            StartOrRefreshHold(MotionCommand::Forward);
            return;
        }
        if (key == 's') {
            StartOrRefreshHold(MotionCommand::Backward);
            return;
        }
        if (key == 'a') {
            StartOrRefreshHold(MotionCommand::Left);
            return;
        }
        if (key == 'd') {
            StartOrRefreshHold(MotionCommand::Right);
            return;
        }
        if (key == 'q') {
            StartOrRefreshHold(MotionCommand::LeftRotate);
            return;
        }
        if (key == 'e') {
            StartOrRefreshHold(MotionCommand::RightRotate);
            return;
        }

        if (key >= '1' && key <= '9') {
            StopHeldCommand();
            controller_->PlayMotion( static_cast<std::size_t>(key - '1'), ControlSource::TerminalKeyboard);
            return;
        }

        if (key == '0' || key == ' ') {
            StopHeldCommand();
            controller_->StopAll(ControlSource::TerminalKeyboard);
        }
    }

    void StartOrRefreshHold(MotionCommand command) {
        const std::int64_t now = NowMs();
        const bool repeated = active_hold_ == command && last_key_time_ms_ > 0 && now - last_key_time_ms_ <= kRepeatDetectionMs;

        if (active_hold_ != command) {
            if (active_hold_ != MotionCommand::None) {
                controller_->StopHoldCommand( active_hold_, ControlSource::TerminalKeyboard);
            }

            active_hold_ = command;
            controller_->StartHoldCommand( command, ControlSource::TerminalKeyboard);
        }

        last_key_time_ms_ = now;
        hold_pending_ = true;
        hold_deadline_ = Clock::now() + std::chrono::milliseconds( repeated ? kRepeatHoldTimeoutMs : kInitialHoldTimeoutMs);
    }

    void StopHeldCommand() {
        if (active_hold_ == MotionCommand::None) return;

        const MotionCommand previous = active_hold_;
        active_hold_ = MotionCommand::None;
        last_key_time_ms_ = 0;
        hold_pending_ = false;

        controller_->StopHoldCommand( previous, ControlSource::TerminalKeyboard);
    }

    void RequestQuit() {
        const std::string message = "[TerminalKeyboard] Esc: exit requested.";
        FRC_HIGHLIGHT(message);
        if (quit_callback_) quit_callback_();
    }

    MotionPublisherController* controller_ = nullptr;
    std::function<void()> quit_callback_;
    std::string input_buffer_;

    termios original_termios_{};
    int original_flags_ = -1;
    bool termios_changed_ = false;
    bool started_ = false;

    bool hold_pending_ = false;
    bool escape_pending_ = false;
    Clock::time_point hold_deadline_{};
    Clock::time_point escape_deadline_{};

    MotionCommand active_hold_ = MotionCommand::None;
    std::int64_t last_key_time_ms_ = 0;
};


class ListenerGamepadControl {
public:
    ListenerGamepadControl(MotionPublisherController* controller,
                           const std::shared_ptr<Listener>& listener)
        : controller_(controller),
          listener_(listener),
          callback_state_(std::make_shared<CallbackState>()) {}

    ~ListenerGamepadControl() { Stop(); }

    bool Start() {
        if (!controller_ || !listener_) {
            FRC_ERROR("[Gamepad] Initialization failed: controller/listener is null.");
            return false;
        }
        if (started_) return true;

        // Do not capture `this` in the Listener callback. The callback may be
        // invoked from the thread that feeds Listener::updateGamepadFromLowState().
        // Keeping callback data in a shared state avoids touching the motion
        // controller from that thread and avoids a dangling-this callback during
        // shutdown.
        const std::shared_ptr<CallbackState> state = callback_state_;
        listener_->setGamepadCallback(
            [state](const CommonGamepad& gamepad) {
                std::uint64_t sequence = 0;
                {
                    std::lock_guard<std::mutex> lock(state->mutex);
                    state->latest_gamepad = gamepad;
                    sequence = ++state->sequence;
                }

                // Temporary diagnostic requested for bring-up: print every
                // CommonGamepad value whenever Listener fires the callback.
                // ListenerGamepadControl::PrintAllGamepadValues(gamepad, sequence);
            });

        started_ = true;
        FRC_SUCCESS("[Gamepad] Listener::setGamepadCallback registered successfully.");
        FRC_HIGHLIGHT("[Gamepad] Axis mapping: lx<0=left, lx>0=right, ly<0=forward, ly>0=backward, rx<0=rotate-left, rx>0=rotate-right; dead-zone protects against stick-center drift.");
        return true;
    }

    // Run motion-controller changes in the main polling thread instead of the
    // Listener callback thread. If several callbacks arrive between two Poll()
    // calls, control uses the newest full gamepad state; diagnostics are still
    // printed for every callback above.
    void Poll() {
        if (!started_ || !callback_state_) return;

        CommonGamepad gamepad;
        std::uint64_t sequence = 0;
        {
            std::lock_guard<std::mutex> lock(callback_state_->mutex);
            if (callback_state_->sequence == last_processed_sequence_) return;

            gamepad = callback_state_->latest_gamepad;
            sequence = callback_state_->sequence;
        }

        last_processed_sequence_ = sequence;
        ApplyGamepadState(gamepad);
    }

    void Stop() {
        if (!started_) return;

        // Unregister first so no new gamepad samples are accepted by this
        // control object while it is being shut down.
        if (listener_) {
            listener_->setGamepadCallback( std::function<void(const CommonGamepad&)>{});
        }

        if (active_hold_ != MotionCommand::None && controller_) {
            controller_->StopHoldCommand( active_hold_, ControlSource::ListenerGamepad);
            active_hold_ = MotionCommand::None;
        }

        started_ = false;
        FRC_INFO("[Gamepad] Listener gamepad callback disabled.");
    }

private:
    struct CallbackState {
        std::mutex mutex;
        CommonGamepad latest_gamepad{};
        std::uint64_t sequence = 0;
    };

    static void AppendButton(std::ostringstream& stream,
                             const char* name,
                             const CommonButton& button) {
        stream << ' ' << name
               << "={pressed:" << static_cast<int>(button.pressed)
               << ",on_press:" << static_cast<int>(button.on_press)
               << ",on_release:" << static_cast<int>(button.on_release)
               << '}';
    }

    static void PrintAllGamepadValues(const CommonGamepad& gamepad, std::uint64_t sequence) {
        {
            std::ostringstream stream;
            stream << std::fixed << std::setprecision(3)
                   << "[Gamepad][callback #" << sequence << "] axes"
                   << " raw_lx=" << gamepad.raw_lx
                   << " raw_ly=" << gamepad.raw_ly
                   << " raw_rx=" << gamepad.raw_rx
                   << " raw_ry=" << gamepad.raw_ry
                   << " raw_lt=" << gamepad.raw_lt
                   << " raw_rt=" << gamepad.raw_rt
                   << " | lx=" << gamepad.lx
                   << " ly=" << gamepad.ly
                   << " rx=" << gamepad.rx
                   << " ry=" << gamepad.ry
                   << " lt=" << gamepad.lt
                   << " rt=" << gamepad.rt;
            FRC_INFO(stream.str());
        }

        {
            std::ostringstream stream;
            stream << "[Gamepad][callback #" << sequence << "] buttons";

            AppendButton(stream, "A", gamepad.A);
            AppendButton(stream, "B", gamepad.B);
            AppendButton(stream, "X", gamepad.X);
            AppendButton(stream, "Y", gamepad.Y);

            AppendButton(stream, "up", gamepad.up);
            AppendButton(stream, "down", gamepad.down);
            AppendButton(stream, "left", gamepad.left);
            AppendButton(stream, "right", gamepad.right);

            AppendButton(stream, "LB", gamepad.LB);
            AppendButton(stream, "RB", gamepad.RB);
            AppendButton(stream, "LT", gamepad.LT);
            AppendButton(stream, "RT", gamepad.RT);

            AppendButton(stream, "L1", gamepad.L1);
            AppendButton(stream, "R1", gamepad.R1);
            AppendButton(stream, "L2", gamepad.L2);
            AppendButton(stream, "R2", gamepad.R2);

            AppendButton(stream, "start", gamepad.start);
            AppendButton(stream, "back", gamepad.back);
            AppendButton(stream, "select", gamepad.select);

            AppendButton(stream, "emergency_btn", gamepad.emergency_btn);
            AppendButton(stream, "moveto_default_pos_btn", gamepad.moveto_default_pos_btn);
            AppendButton(stream, "start_policy_btn", gamepad.start_policy_btn);
            AppendButton(stream, "hold_position_mode_btn", gamepad.hold_position_mode_btn);
            AppendButton(stream, "cmd_reset_btn", gamepad.cmd_reset_btn);
            AppendButton(stream, "cycle_task_btn", gamepad.cycle_task_btn);

            AppendButton(stream, "mocap_cmd_emergency_btn", gamepad.mocap_cmd_emergency_btn);
            AppendButton(stream, "mocap_cmd_moveto_default_pos_btn", gamepad.mocap_cmd_moveto_default_pos_btn);
            AppendButton(stream, "mocap_cmd_start_policy_btn", gamepad.mocap_cmd_start_policy_btn);

            FRC_INFO(stream.str());
        }
    }

    static MotionCommand CommandFromGamepad(const CommonGamepad& gamepad) {
        constexpr float kMinimumAxisDeadZone = 0.15f;
        const float dead_zone = std::max(kMinimumAxisDeadZone, gamepad.dead_zone);
        const float lx = std::abs(gamepad.lx) > dead_zone ? gamepad.lx : 0.0f;
        const float ly = std::abs(gamepad.ly) > dead_zone ? gamepad.ly : 0.0f;
        const float rx = std::abs(gamepad.rx) > dead_zone ? gamepad.rx : 0.0f;
        const float abs_lx = std::abs(lx);
        const float abs_ly = std::abs(ly);
        const float abs_rx = std::abs(rx);
        if (abs_lx == 0.0f && abs_ly == 0.0f && abs_rx == 0.0f) return MotionCommand::None;
        if (abs_ly >= abs_lx && abs_ly >= abs_rx) return ly > 0.0f ? MotionCommand::Forward : MotionCommand::Backward;
        if (abs_lx >= abs_rx) return lx < 0.0f ? MotionCommand::Left : MotionCommand::Right;
        return rx < 0.0f ? MotionCommand::LeftRotate : MotionCommand::RightRotate;
    }

    void ApplyGamepadState(const CommonGamepad& gamepad) {
        if (!controller_) return;

        const MotionCommand next_hold = CommandFromGamepad(gamepad);
        if (next_hold == active_hold_) return;

        if (active_hold_ != MotionCommand::None) {
            controller_->StopHoldCommand(
                active_hold_, ControlSource::ListenerGamepad);
        }

        active_hold_ = MotionCommand::None;

        if (next_hold != MotionCommand::None) {
            if (controller_->StartHoldCommand(
                    next_hold, ControlSource::ListenerGamepad)) {
                active_hold_ = next_hold;
            } else {
                FRC_WARN("[Gamepad] Failed to start command: "
                         << CommandName(next_hold));
            }
        }
    }

    MotionPublisherController* controller_ = nullptr;
    std::shared_ptr<Listener> listener_ = nullptr;
    std::shared_ptr<CallbackState> callback_state_;

    MotionCommand active_hold_ = MotionCommand::None;
    std::uint64_t last_processed_sequence_ = 0;
    bool started_ = false;
};

// -----------------------------------------------------------------------------
// Robot LowState -> Listener bridge
//
// DDS transport/IDL depends on cfg->robot_name:
//   wlrobot_o1 -> wlrobot::robot::ChannelSubscriber<agile::msg::dds_::LowState_>
//   otherwise  -> unitree::robot::ChannelSubscriber<unitree_hg::msg::dds_::LowState_>
//
// This bridge deliberately does not parse the 40-byte gamepad protocol. It only
// forwards LowState::wireless_remote() to Listener. Listener still selects
// parseUnitree / parseLogitech / parseCommonGamepad from cfg->gamepad_type.
// -----------------------------------------------------------------------------
class RobotLowStateGamepadBridge {
public:
    using UnitreeLowState = unitree_hg::msg::dds_::LowState_;
    using WlrobotLowState = agile::msg::dds_::LowState_;

    RobotLowStateGamepadBridge(
        const std::shared_ptr<const BaseRobotConfig>& config,
        const std::shared_ptr<Listener>& listener)
        : config_(config), listener_(listener) {}

    ~RobotLowStateGamepadBridge() { Stop(); }

    bool Start() {
        if (started_) return true;
        if (!config_ || !listener_) {
            FRC_ERROR("[Gamepad.LowState] Initialization failed: config/listener is null.");
            return false;
        }
        if (config_->lowstate_topic.empty()) {
            FRC_ERROR("[Gamepad.LowState] cfg->lowstate_topic is empty.");
            return false;
        }

        if (config_->robot_name == "wlrobot_o1") {
            return StartWlrobot();
        }
        return StartUnitree();
    }

    void Stop() {
        if (!started_ && !unitree_lowstate_subscriber_ && !wlrobot_lowstate_subscriber_) {
            return;
        }

        // Only one of these exists for a given robot, but resetting both keeps
        // shutdown idempotent and makes switching branches obvious.
        unitree_lowstate_subscriber_.reset();
        wlrobot_lowstate_subscriber_.reset();
        started_ = false;
        FRC_INFO("[Gamepad.LowState] Subscriber stopped.");
    }

private:
    bool StartUnitree() {
        try {
            FRC_INFO("[Gamepad.LowState] robot=" << config_->robot_name << "; DDS=unitree; topic=" << config_->lowstate_topic);

            unitree_lowstate_subscriber_ = std::make_unique<unitree::robot::ChannelSubscriber<UnitreeLowState>>( config_->lowstate_topic);
            FRC_INFO("[Gamepad.LowState] Unitree subscriber object created; calling InitChannel...");

            unitree_lowstate_subscriber_->InitChannel(
                [this](const void* message) {
                    this->UnitreeLowStateHgHandler(message);
                    if (!is_receive_lowstate_.exchange(true)) FRC_HIGHLIGHT("[RobotLowStateGamepadBridge.StartUnitree] Received first lowstate message.");
                },
                1);
        } catch (const std::exception& e) {
            unitree_lowstate_subscriber_.reset();
            FRC_ERROR("[Gamepad.LowState] Failed to initialize Unitree subscriber: " << e.what());
            return false;
        }

        started_ = true;
        FRC_SUCCESS("[Gamepad.LowState] Unitree LowState subscribed: " << config_->lowstate_topic << "; wireless_remote will be forwarded to Listener.");
        return true;
    }

    bool StartWlrobot() {
        try {
            FRC_INFO("[Gamepad.LowState] robot=" << config_->robot_name << "; DDS=wlrobot; topic=" << config_->lowstate_topic);

            wlrobot_lowstate_subscriber_ = std::make_unique<unitree::robot::ChannelSubscriber<WlrobotLowState>>( config_->lowstate_topic);
            FRC_INFO("[Gamepad.LowState] wlrobot subscriber object created; calling InitChannel...");

            wlrobot_lowstate_subscriber_->InitChannel(
                [this](const void* message) {
                    this->WlrobotLowStateHgHandler(message);
                    if (!is_receive_lowstate_.exchange(true)) FRC_HIGHLIGHT("[RobotLowStateGamepadBridge.StartWlrobot] Received first lowstate message.");
                },
                1);
        } catch (const std::exception& e) {
            wlrobot_lowstate_subscriber_.reset();
            FRC_ERROR("[Gamepad.LowState] Failed to initialize wlrobot subscriber: " << e.what());
            return false;
        }

        started_ = true;
        FRC_SUCCESS("[Gamepad.LowState] wlrobot LowState subscribed: "
                    << config_->lowstate_topic
                    << "; wireless_remote will be forwarded to Listener.");
        return true;
    }

    void UnitreeLowStateHgHandler(const void* message) {
        if (!message || !listener_) return;

        const UnitreeLowState& msg = *static_cast<const UnitreeLowState*>(message);
        // Keep the same known-good forwarding form used by the existing robot
        // code: LowState wireless_remote is a fixed 40-byte gamepad payload.
        listener_->updateGamepadFromLowState(&msg.wireless_remote()[0], 40);
    }

    void WlrobotLowStateHgHandler(const void* message) {
        if (!message || !listener_) return;

        const WlrobotLowState& msg = *static_cast<const WlrobotLowState*>(message);
        // wlrobot_o1 uses agile::msg::dds_::LowState_, but the Listener-facing
        // payload remains the same 40-byte wireless_remote buffer.
        listener_->updateGamepadFromLowState(&msg.wireless_remote()[0], 40);
    }

    std::shared_ptr<const BaseRobotConfig> config_;
    std::shared_ptr<Listener> listener_;
    std::unique_ptr<unitree::robot::ChannelSubscriber<UnitreeLowState>> unitree_lowstate_subscriber_;
    std::unique_ptr<unitree::robot::ChannelSubscriber<WlrobotLowState>> wlrobot_lowstate_subscriber_;
    bool started_ = false;
    std::atomic<bool> is_receive_lowstate_{false};
};

class MotionWebServer {
public:
    explicit MotionWebServer(MotionPublisherController* controller) : controller_(controller) {}

    ~MotionWebServer() { Stop(); }

    void SetToken(std::string token) { token_ = std::move(token); }

    bool Start(const std::string& bind_ip, uint16_t port) {
        if (listen_fd_ >= 0) return true;

        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_port = htons(port);
        if (::inet_pton(AF_INET, bind_ip.c_str(), &address.sin_addr) != 1) {
            FRC_ERROR("[Web] Invalid IPv4 address: " << bind_ip);
            return false;
        }

        const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
        if (fd < 0) {
            FRC_ERROR("[Web] socket() failed: " << std::strerror(errno));
            return false;
        }

        int reuse = 1;
        ::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
        if (!SetNonBlocking(fd)) {
            FRC_ERROR("[Web] Failed to set non-blocking mode: " << std::strerror(errno));
            ::close(fd);
            return false;
        }

        if (::bind(fd, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) != 0) {
            FRC_ERROR("[Web] bind() failed: " << std::strerror(errno));
            ::close(fd);
            return false;
        }
        if (::listen(fd, 16) != 0) {
            FRC_ERROR("[Web] listen() failed: " << std::strerror(errno));
            ::close(fd);
            return false;
        }

        listen_fd_ = fd;
        bind_ip_ = bind_ip;
        port_ = port;
        last_watchdog_check_ = Clock::now();

        {
            std::ostringstream stream;
            stream << "[Web] Web control server started, listening on " << bind_ip_ << ":" << port_;
            FRC_INFO(stream.str());
        }
        for (const std::string& url : AccessibleUrls()) {
            FRC_INFO("[Web] Control URL: " << url);
        }
        if (token_.empty()) {
            FRC_INFO("[Web] Access token is empty; any device on the LAN that can reach this port can control the program.");
        } else {
            FRC_INFO("[Web] API access token is enabled; enter the value passed with --web-token in the web page.");
        }
        return true;
    }

    void Stop() {
        StopRemoteHold();
        for (Client& client : clients_) {
            if (client.fd >= 0) ::close(client.fd);
        }
        clients_.clear();
        if (listen_fd_ >= 0) {
            ::close(listen_fd_);
            listen_fd_ = -1;
            FRC_INFO("[Web] Web control server stopped.");
        }
    }

    void Poll() {
        if (listen_fd_ < 0) return;
        AcceptPendingConnections();
        ReadClients();
        const auto now = Clock::now();
        if (now - last_watchdog_check_ >= std::chrono::milliseconds(100)) {
            last_watchdog_check_ = now;
            CheckRemoteHoldWatchdog();
        }
    }

private:
    using Clock = std::chrono::steady_clock;
    static constexpr std::chrono::milliseconds kRemoteHoldTimeout{1200};
    static constexpr std::size_t kMaximumRequestBytes = 64 * 1024;

    struct Client {
        int fd = -1;
        std::string peer;
        std::string buffer;
    };

    static bool SetNonBlocking(int fd) {
        const int flags = ::fcntl(fd, F_GETFL, 0);
        return flags >= 0 && ::fcntl(fd, F_SETFL, flags | O_NONBLOCK) == 0;
    }

    std::vector<std::string> AccessibleUrls() const {
        std::vector<std::string> urls;
        auto add = [&](const std::string& ip) {
            const std::string url = "http://" + ip + ":" + std::to_string(port_) + "/";
            if (std::find(urls.begin(), urls.end(), url) == urls.end()) urls.push_back(url);
        };

        if (bind_ip_ == "0.0.0.0") {
            add("127.0.0.1");
            ifaddrs* interfaces = nullptr;
            if (::getifaddrs(&interfaces) == 0) {
                for (ifaddrs* item = interfaces; item != nullptr; item = item->ifa_next) {
                    if (!item->ifa_addr || item->ifa_addr->sa_family != AF_INET) continue;
                    const sockaddr_in* sin = reinterpret_cast<const sockaddr_in*>(item->ifa_addr);
                    char text[INET_ADDRSTRLEN] = {};
                    if (!::inet_ntop(AF_INET, &sin->sin_addr, text, sizeof(text))) continue;
                    const std::string ip(text);
                    if (ip != "127.0.0.1") add(ip);
                }
                ::freeifaddrs(interfaces);
            }
        } else {
            add(bind_ip_);
        }
        if (urls.empty()) add("127.0.0.1");
        return urls;
    }

    void AcceptPendingConnections() {
        while (true) {
            sockaddr_in peer_address{};
            socklen_t peer_length = sizeof(peer_address);
            const int client_fd = ::accept( listen_fd_, reinterpret_cast<sockaddr*>(&peer_address), &peer_length);
            if (client_fd < 0) {
                if (errno == EAGAIN || errno == EWOULDBLOCK) return;
                if (errno == EINTR) continue;
                FRC_ERROR("[Web] accept() failed: " << std::strerror(errno));
                return;
            }

            SetNonBlocking(client_fd);
            char peer_text[INET_ADDRSTRLEN] = {};
            ::inet_ntop(AF_INET, &peer_address.sin_addr, peer_text, sizeof(peer_text));
            Client client;
            client.fd = client_fd;
            client.peer = peer_text[0] ? peer_text : "unknown";
            client.buffer.reserve(4096);
            clients_.push_back(std::move(client));
        }
    }

    static bool RequestComplete(const std::string& buffer, std::size_t* total_bytes) {
        const std::size_t header_end = buffer.find("\r\n\r\n");
        if (header_end == std::string::npos) return false;

        std::size_t content_length = 0;
        std::istringstream headers(buffer.substr(0, header_end));
        std::string line;
        std::getline(headers, line);  // request line
        while (std::getline(headers, line)) {
            if (!line.empty() && line.back() == '\r') line.pop_back();
            const std::size_t colon = line.find(':');
            if (colon == std::string::npos) continue;
            const std::string name = ToLower(Trim(line.substr(0, colon)));
            if (name == "content-length") {
                try {
                    content_length = static_cast<std::size_t>( std::stoull(Trim(line.substr(colon + 1))));
                } catch (...) {
                    content_length = 0;
                }
            }
        }
        *total_bytes = header_end + 4 + content_length;
        return buffer.size() >= *total_bytes;
    }

    void ReadClients() {
        for (std::size_t i = 0; i < clients_.size();) {
            Client& client = clients_[i];
            bool remove = false;

            while (!remove) {
                char chunk[8192];
                const ssize_t count = ::recv(client.fd, chunk, sizeof(chunk), 0);
                if (count > 0) {
                    client.buffer.append(chunk, static_cast<std::size_t>(count));
                    if (client.buffer.size() > kMaximumRequestBytes) {
                        SendText(client.fd, 413, "Payload Too Large", "request too large");
                        remove = true;
                        break;
                    }
                    continue;
                }
                if (count == 0) {
                    remove = true;
                    break;
                }
                if (errno == EINTR) continue;
                if (errno == EAGAIN || errno == EWOULDBLOCK) break;
                remove = true;
                break;
            }

            if (!remove) {
                std::size_t total_bytes = 0;
                if (RequestComplete(client.buffer, &total_bytes)) {
                    HandleRequest(client.fd, client.peer, client.buffer.substr(0, total_bytes));
                    remove = true;
                }
            }

            if (remove) {
                if (client.fd >= 0) ::close(client.fd);
                clients_.erase(clients_.begin() + static_cast<std::ptrdiff_t>(i));
            } else {
                ++i;
            }
        }
    }

    static std::string Trim(const std::string& value) {
        std::size_t begin = 0;
        while (begin < value.size() && std::isspace(static_cast<unsigned char>(value[begin]))) ++begin;
        std::size_t end = value.size();
        while (end > begin && std::isspace(static_cast<unsigned char>(value[end - 1]))) --end;
        return value.substr(begin, end - begin);
    }

    static std::string ToLower(std::string value) {
        for (char& ch : value) {
            ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
        }
        return value;
    }

    static std::string UrlDecode(const std::string& value) {
        std::string result;
        result.reserve(value.size());
        for (std::size_t i = 0; i < value.size(); ++i) {
            const char ch = value[i];
            if (ch == '+') {
                result.push_back(' ');
            } else if (ch == '%' && i + 2 < value.size()) {
                const auto hex = [](char c) -> int {
                    if (c >= '0' && c <= '9') return c - '0';
                    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
                    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
                    return -1;
                };
                const int hi = hex(value[i + 1]);
                const int lo = hex(value[i + 2]);
                if (hi >= 0 && lo >= 0) {
                    result.push_back(static_cast<char>((hi << 4) | lo));
                    i += 2;
                } else {
                    result.push_back(ch);
                }
            } else {
                result.push_back(ch);
            }
        }
        return result;
    }

    static std::string QueryValue(const std::string& query, const std::string& key) {
        std::size_t begin = 0;
        while (begin <= query.size()) {
            const std::size_t end = query.find('&', begin);
            const std::string item = query.substr( begin, end == std::string::npos ? std::string::npos : end - begin);
            const std::size_t equal = item.find('=');
            const std::string name = UrlDecode(item.substr(0, equal));
            if (name == key) {
                return equal == std::string::npos ? std::string() :
                    UrlDecode(item.substr(equal + 1));
            }
            if (end == std::string::npos) break;
            begin = end + 1;
        }
        return {};
    }

    static std::string JsonEscape(const std::string& value) {
        std::ostringstream out;
        for (unsigned char ch : value) {
            switch (ch) {
                case '"': out << "\\\""; break;
                case '\\': out << "\\\\"; break;
                case '\b': out << "\\b"; break;
                case '\f': out << "\\f"; break;
                case '\n': out << "\\n"; break;
                case '\r': out << "\\r"; break;
                case '\t': out << "\\t"; break;
                default:
                    if (ch < 0x20) {
                        out << "\\u" << std::hex << std::setw(4) << std::setfill('0') << static_cast<int>(ch) << std::dec << std::setfill(' ');
                    } else {
                        out << static_cast<char>(ch);
                    }
            }
        }
        return out.str();
    }

    static const char* WebCommandName(MotionCommand command) {
        switch (command) {
            case MotionCommand::Forward: return "forward";
            case MotionCommand::Backward: return "backward";
            case MotionCommand::Left: return "left";
            case MotionCommand::Right: return "right";
            case MotionCommand::LeftRotate: return "left_rotate";
            case MotionCommand::RightRotate: return "right_rotate";
            case MotionCommand::Motion: return "motion";
            case MotionCommand::None:
            default: return "idle";
        }
    }

    static MotionCommand ParseHoldCommand(const std::string& value) {
        if (value == "forward") return MotionCommand::Forward;
        if (value == "backward" || value == "back") return MotionCommand::Backward;
        if (value == "left") return MotionCommand::Left;
        if (value == "right") return MotionCommand::Right;
        if (value == "left_rotate" || value == "left_rotat") return MotionCommand::LeftRotate;
        if (value == "right_rotate" || value == "right_rotat") return MotionCommand::RightRotate;
        return MotionCommand::None;
    }

    bool IsAuthorized(const std::unordered_map<std::string, std::string>& headers) const {
        if (token_.empty()) return true;
        const auto found = headers.find("x-motion-token");
        return found != headers.end() && found->second == token_;
    }

    std::string BuildStatusJson() const {
        std::ostringstream out;
        out << std::setprecision(9);
        out << "{\"ok\":true" << ",\"robot\":\"" << JsonEscape(controller_->RobotName()) << "\"" << ",\"topic\":\"" << JsonEscape(controller_->TopicName()) << "\"" << ",\"poseKey\":\"" << JsonEscape(controller_->PoseKey()) << "\"" << ",\"publishMode\":\"" << JsonEscape(controller_->PublishModeString()) << "\"" << ",\"pointCount\":" << controller_->PointCount() << ",\"active\":\"" << JsonEscape(controller_->ActiveClipName()) << "\"" << ",\"activeCommand\":\"" << WebCommandName(controller_->ActiveCommand()) << "\"" << ",\"activeControlSource\":\"" << ControlSourceName(controller_->ActiveControlSource()) << "\"" << ",\"activeMotionIndex\":" << controller_->ActiveMotionIndex() << ",\"frameIndex\":" << controller_->CurrentFrameIndex() << ",\"frameCount\":" << controller_->ActiveClipFrameCount() << ",\"publishedFrames\":" << controller_->TotalPublishedFrames() << ",\"timestamp\":" << controller_->Timestamp();

        const Vec3& position = controller_->PublishedRootXyz();
        out << ",\"root\":{\"x\":" << position[0] << ",\"y\":" << position[1] << ",\"z\":" << position[2] << ",\"yaw\":" << controller_->PublishedRootYaw() << "}";

        const PoseFrame& frame = controller_->PublishedFrame();
        out << ",\"points\":[";
        const std::size_t web_point_count = std::min(controller_->PointCount(), frame.point_count);
        for (std::size_t joint = 0; joint < web_point_count; ++joint) {
            if (joint) out << ',';
            const std::size_t source_joint = controller_->Uses23SourceFor15() ? kSelected15From23[joint] : joint;
            const std::size_t xyz = source_joint * 3;
            const std::size_t wxyz = source_joint * 4;
            out << "{\"index\":" << joint << ",\"x\":" << frame.xyz[xyz] << ",\"y\":" << frame.xyz[xyz + 1] << ",\"z\":" << frame.xyz[xyz + 2] << ",\"w\":" << frame.wxyz[wxyz] << ",\"qx\":" << frame.wxyz[wxyz + 1] << ",\"qy\":" << frame.wxyz[wxyz + 2] << ",\"qz\":" << frame.wxyz[wxyz + 3] << "}";
        }
        out << "]";

        out << ",\"motions\":[";
        bool first = true;
        for (std::size_t i = 0; i < controller_->MotionCount(); ++i) {
            const MotionClip* clip = controller_->MotionAt(i);
            if (!clip) continue;
            if (!first) out << ',';
            first = false;
            out << "{\"index\":" << i << ",\"key\":" << (i + 1) << ",\"name\":\"" << JsonEscape(clip->name) << "\"" << ",\"path\":\"" << JsonEscape(clip->relative_path) << "\"" << ",\"fps\":" << clip->fps << ",\"frames\":" << clip->frames.size() << "}";
        }
        out << "]" << ",\"remoteHold\":\"" << WebCommandName(remote_hold_command_) << "\"" << ",\"tokenRequired\":" << (token_.empty() ? "false" : "true") << "}";
        return out.str();
    }

    void HandleRequest(int fd, const std::string& peer, const std::string& request) {
        const std::size_t header_end = request.find("\r\n\r\n");
        if (header_end == std::string::npos) {
            SendText(fd, 400, "Bad Request", "invalid HTTP request");
            return;
        }

        std::istringstream stream(request.substr(0, header_end));
        std::string request_line;
        if (!std::getline(stream, request_line)) {
            SendText(fd, 400, "Bad Request", "missing request line");
            return;
        }
        if (!request_line.empty() && request_line.back() == '\r') request_line.pop_back();

        std::istringstream request_parts(request_line);
        std::string method;
        std::string target;
        std::string version;
        request_parts >> method >> target >> version;
        if (method.empty() || target.empty()) {
            SendText(fd, 400, "Bad Request", "invalid request line");
            return;
        }

        std::unordered_map<std::string, std::string> headers;
        std::string line;
        while (std::getline(stream, line)) {
            if (!line.empty() && line.back() == '\r') line.pop_back();
            const std::size_t colon = line.find(':');
            if (colon == std::string::npos) continue;
            headers[ToLower(Trim(line.substr(0, colon)))] = Trim(line.substr(colon + 1));
        }

        const std::size_t question = target.find('?');
        const std::string path = UrlDecode(target.substr(0, question));
        const std::string query = question == std::string::npos ? std::string() : target.substr(question + 1);

        if (method == "GET" && path == "/") {
            SendHtml(fd, WebPageHtml());
            return;
        }
        if (method == "GET" && path == "/favicon.ico") {
            SendResponse(fd, 204, "No Content", "text/plain; charset=utf-8", "");
            return;
        }
        if (method == "GET" && path == "/api/ping") {
            SendJson(fd, 200, "OK", std::string("{\"ok\":true,\"tokenRequired\":") + (token_.empty() ? "false}" : "true}"));
            return;
        }

        if (!IsAuthorized(headers)) {
            FRC_WARN("[Web] Rejected unauthorized request: peer=" << peer << "; path=" << path);
            SendJson(fd, 401, "Unauthorized", "{\"ok\":false,\"error\":\"unauthorized\",\"message\":\"Access token is missing or incorrect\"}");
            return;
        }

        if (method == "GET" && path == "/api/status") {
            SendJson(fd, 200, "OK", BuildStatusJson());
            return;
        }

        if (method != "POST") {
            SendText(fd, 405, "Method Not Allowed", "POST required");
            return;
        }

        if (path == "/api/hold/start") {
            const MotionCommand command = ParseHoldCommand(QueryValue(query, "command"));
            if (command == MotionCommand::None) {
                SendApiError(fd, 400, "Invalid hold-action command");
                return;
            }
            if (!controller_->StartHoldCommand(command, ControlSource::Web)) {
                SendApiError(fd, 409, "The current action cannot be taken over by this hold command");
                return;
            }
            remote_hold_command_ = command;
            last_remote_heartbeat_ = Clock::now();
            SendJson(fd, 200, "OK", BuildStatusJson());
            return;
        }

        if (path == "/api/heartbeat") {
            const MotionCommand command = ParseHoldCommand(QueryValue(query, "command"));
            if (command != MotionCommand::None && command == remote_hold_command_ && controller_->IsCommandRequested(command, ControlSource::Web)) last_remote_heartbeat_ = Clock::now();
            SendJson(fd, 200, "OK", BuildStatusJson());
            return;
        }

        if (path == "/api/hold/stop") {
            const MotionCommand command = ParseHoldCommand(QueryValue(query, "command"));
            if (command != MotionCommand::None) {
                controller_->StopHoldCommand(command, ControlSource::Web);
            }
            if (remote_hold_command_ == command) remote_hold_command_ = MotionCommand::None;
            SendJson(fd, 200, "OK", BuildStatusJson());
            return;
        }

        if (path == "/api/motion") {
            const std::string value = QueryValue(query, "index");
            int index = -1;
            try {
                std::size_t consumed = 0;
                index = std::stoi(value, &consumed);
                if (consumed != value.size()) index = -1;
            } catch (...) {
                index = -1;
            }
            if (index < 0 || static_cast<std::size_t>(index) >= controller_->MotionCount()) {
                SendApiError(fd, 400, "Invalid motion index");
                return;
            }
            StopRemoteHold();
            controller_->PlayMotion(static_cast<std::size_t>(index), ControlSource::Web);
            SendJson(fd, 200, "OK", BuildStatusJson());
            return;
        }

        if (path == "/api/stop") {
            StopRemoteHold();
            controller_->StopAll(ControlSource::Web);
            SendJson(fd, 200, "OK", BuildStatusJson());
            return;
        }

        if (path == "/api/reload") {
            StopRemoteHold();
            controller_->ReloadMotions(ControlSource::Web);
            SendJson(fd, 200, "OK", BuildStatusJson());
            return;
        }

        SendText(fd, 404, "Not Found", "not found");
    }

    void CheckRemoteHoldWatchdog() {
        if (remote_hold_command_ == MotionCommand::None) return;
        if (!controller_->IsCommandRequested(remote_hold_command_, ControlSource::Web)) {
            remote_hold_command_ = MotionCommand::None;
            return;
        }
        if (Clock::now() - last_remote_heartbeat_ <= kRemoteHoldTimeout) return;

        const MotionCommand timed_out = remote_hold_command_;
        remote_hold_command_ = MotionCommand::None;
        controller_->StopHoldCommand(timed_out, ControlSource::Web);
        FRC_WARN("[Web] Hold heartbeat timed out; stopping automatically: command=" << CommandName(timed_out));
    }

    void StopRemoteHold() {
        if (remote_hold_command_ == MotionCommand::None) return;
        const MotionCommand command = remote_hold_command_;
        remote_hold_command_ = MotionCommand::None;
        controller_->StopHoldCommand(command, ControlSource::Web);
    }

    void SendApiError(int fd, int status, const std::string& message) {
        FRC_WARN("[Web] API request rejected: status=" << status << "; message=" << message);
        SendJson(fd, status, status == 400 ? "Bad Request" : "Conflict", "{\"ok\":false,\"message\":\"" + JsonEscape(message) + "\"}");
    }

    static void SendJson( int fd, int status, const std::string& reason, const std::string& json) {
        SendResponse(fd, status, reason, "application/json; charset=utf-8", json);
    }

    static void SendHtml(int fd, const std::string& html) {
        SendResponse(fd, 200, "OK", "text/html; charset=utf-8", html);
    }

    static void SendText( int fd, int status, const std::string& reason, const std::string& body) {
        SendResponse(fd, status, reason, "text/plain; charset=utf-8", body);
    }

    static void SendResponse( int fd, int status, const std::string& reason, const std::string& content_type, const std::string& body) {
        std::ostringstream header;
        header << "HTTP/1.1 " << status << ' ' << reason << "\r\n" << "Content-Type: " << content_type << "\r\n" << "Content-Length: " << body.size() << "\r\n" << "Cache-Control: no-store\r\n" << "X-Content-Type-Options: nosniff\r\n" << "X-Frame-Options: DENY\r\n" << "Content-Security-Policy: default-src 'self'; " "script-src 'unsafe-inline'; style-src 'unsafe-inline'; " "connect-src 'self'\r\n" << "Connection: close\r\n\r\n";
        const std::string response = header.str() + body;

        std::size_t sent = 0;
        while (sent < response.size()) {
            const ssize_t count = ::send( fd, response.data() + sent, response.size() - sent, MSG_NOSIGNAL);
            if (count > 0) {
                sent += static_cast<std::size_t>(count);
                continue;
            }
            if (count < 0 && errno == EINTR) continue;
            break;
        }
    }

    static const std::string& WebPageHtml() {
        static const std::string html = R"HTML(

<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
  <meta name="theme-color" content="#111827">
  <title>Robot Motion Control and Mocap Pose</title>
  <style>
    :root{color-scheme:dark;--bg:#0b1220;--panel:#111827;--card:#172033;--line:#2b3951;--text:#f8fafc;--muted:#94a3b8;--accent:#3b82f6;--danger:#ef4444;--ok:#22c55e}
    *{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
    body{margin:0;background:var(--bg);color:var(--text);font-family:system-ui,-apple-system,"Segoe UI",sans-serif;touch-action:manipulation}
    main{width:min(1180px,100%);margin:auto;padding:16px;display:grid;gap:14px}
    header{display:flex;align-items:center;justify-content:space-between;gap:12px;flex-wrap:wrap}
    h1{font-size:22px;margin:0}.sub{color:var(--muted);font-size:13px}.badge{padding:6px 10px;border-radius:999px;background:#3b82f622;color:#93c5fd;font-size:13px}
    .panel{background:var(--panel);border:1px solid var(--line);border-radius:16px;padding:14px}
    .status-grid{display:grid;grid-template-columns:repeat(4,minmax(0,1fr));gap:10px}
    .stat{background:var(--card);border-radius:12px;padding:10px;min-width:0}.stat small{display:block;color:var(--muted);margin-bottom:4px}.stat strong{display:block;overflow:hidden;text-overflow:ellipsis;white-space:nowrap}
    .layout{display:grid;grid-template-columns:1fr 1fr;gap:14px}.section-title{margin:0;font-size:16px}
    .pad{display:grid;grid-template-columns:repeat(3,1fr);gap:10px;max-width:480px;margin:auto}
    button{border:1px solid var(--line);background:var(--card);color:var(--text);border-radius:14px;padding:14px 8px;font-size:16px;font-weight:650;min-height:72px;cursor:pointer;user-select:none}
    button:active,button.active{background:var(--accent);border-color:#60a5fa}.stop{background:#3f1720;border-color:#7f1d1d}.stop:active{background:var(--danger)}
    .motions{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:10px}.motion{text-align:left;min-height:66px}.motion span{display:block;color:var(--muted);font-size:12px;margin-top:4px}.motion.active span{color:#dbeafe}
    .toolbar{display:flex;gap:8px;align-items:end;flex-wrap:wrap}.field{flex:1;min-width:180px}.field label{display:block;color:var(--muted);font-size:12px;margin-bottom:5px}input{width:100%;border:1px solid var(--line);background:var(--card);color:var(--text);border-radius:10px;padding:10px;font-size:16px}.small-btn{min-height:42px;padding:8px 14px;font-size:14px}
    .viewer-head{display:flex;align-items:center;justify-content:space-between;gap:12px;flex-wrap:wrap;margin-bottom:10px}.viewer-tools{display:flex;align-items:center;gap:12px;flex-wrap:wrap}.legend{font-size:12px;color:var(--muted)}
    #poseCanvas{display:block;width:100%;height:500px;background:#080d18;border:1px solid var(--line);border-radius:12px;touch-action:none;cursor:grab}#poseCanvas:active{cursor:grabbing}
    #message{min-height:24px;color:var(--muted);font-size:13px;margin-top:8px}.ok{color:#86efac!important}.error{color:#fca5a5!important}
    @media(max-width:760px){.status-grid{grid-template-columns:repeat(2,minmax(0,1fr))}.layout{grid-template-columns:1fr}.pad button{min-height:68px}.motions{grid-template-columns:1fr}#poseCanvas{height:390px}}
  </style>
</head>
<body>
<main>
  <header>
    <div><h1>Robot Motion Control and 15-Point Pose</h1><div class="sub">xyz + wxyz quaternion per point · click a red dot for XYZ · left-drag to rotate · Shift + left-drag to pan · mouse wheel to zoom</div></div>
    <div id="connection" class="badge">Connecting...</div>
  </header>

  <section class="panel">
    <div class="toolbar">
      <div class="field"><label for="token">Access token (same as --web-token)</label><input id="token" type="password" autocomplete="current-password" placeholder="Optional"></div>
      <button id="applyToken" class="small-btn" type="button">Apply Token</button>
      <button id="reload" class="small-btn" type="button">Rescan Motions</button>
    </div>
    <div id="message" aria-live="polite"></div>
  </section>

  <section class="panel status-grid">
    <div class="stat"><small>Robot</small><strong id="robot">-</strong></div>
    <div class="stat"><small>Topic</small><strong id="topic">-</strong></div>
    <div class="stat"><small>Message Type</small><strong id="publishMode">-</strong></div>
    <div class="stat"><small>Point Count</small><strong id="pointCount">-</strong></div>
    <div class="stat"><small>Root X</small><strong id="rootX">-</strong></div>
    <div class="stat"><small>Root Y</small><strong id="rootY">-</strong></div>
    <div class="stat"><small>Root Z</small><strong id="rootZ">-</strong></div>
    <div class="stat"><small>Yaw</small><strong id="yaw">-</strong></div>
    <div class="stat"><small>Active Action</small><strong id="active">idle</strong></div>
    <div class="stat"><small>Frames</small><strong id="frames">-</strong></div>
  </section>

  <section class="panel">
    <div class="viewer-head">
      <div><h2 class="section-title">Live Mocap Pose</h2><div class="sub">Fixed world coordinates: X/Y=-3..3, Z=0..1.5, grid spacing 0.3; click a red dot to show/hide its raw XYZ; axis mode shows local red/green/blue orientation axes</div></div>
      <div class="viewer-tools"><span class="legend">Left-drag: rotate · Shift + left-drag: pan · wheel: zoom</span><button id="poseMode" class="small-btn" type="button">Switch to Axes</button></div>
    </div>
    <canvas id="poseCanvas"></canvas>
  </section>

  <div class="layout">
    <section class="panel">
      <h2 class="section-title" style="margin-bottom:12px">Translation and Rotation (Hold Button)</h2>
      <div class="pad">
        <button data-hold="left_rotate" type="button">↶<br>Turn Left Q</button>
        <button data-hold="forward" type="button">↑<br>Forward W</button>
        <button data-hold="right_rotate" type="button">↷<br>Turn Right E</button>
        <button data-hold="left" type="button">←<br>Move Left A</button>
        <button id="stop" class="stop" type="button">■<br>Stop All</button>
        <button data-hold="right" type="button">→<br>Move Right D</button>
        <div></div><button data-hold="backward" type="button">↓<br>Backward S</button><div></div>
      </div>
    </section>

    <section class="panel">
      <h2 class="section-title" style="margin-bottom:12px">One-Shot Motions (Number Keys 1-9)</h2>
      <div id="motions" class="motions"><div class="sub">Loading motion list...</div></div>
    </section>
  </div>
</main>
<script>
(() => {
  const $ = id => document.getElementById(id);
  const connection = $('connection');
  const message = $('message');
  const tokenInput = $('token');
  const canvas = $('poseCanvas');
  const ctx = canvas.getContext('2d');
  let token = '';
  let held = null;
  let heldButton = null;
  let heartbeatTimer = null;
  let holdGeneration = 0;
  let polling = false;
  let posePoints = [];
  let poseMode = 0;
  let viewYaw = -0.72;
  let viewPitch = 0.48;
  let zoom = 2.3;
  let viewCenter = {x:0,y:0,z:.75};
  let drag = null;
  let hitTargets = [];
  const xyzVisiblePoints = new Set();
  const keyMap = {w:'forward',arrowup:'forward',s:'backward',arrowdown:'backward',a:'left',arrowleft:'left',d:'right',arrowright:'right',q:'left_rotate',e:'right_rotate'};

  function headers(){ return token ? {'X-Motion-Token':token} : {}; }
  async function api(path, method='GET'){
    const response = await fetch(path,{method,headers:headers(),cache:'no-store'});
    let data = {};
    try{ data = await response.json(); }catch(_){ }
    if(!response.ok){
      const error = new Error(data.message || `HTTP ${response.status}`);
      error.status = response.status;
      throw error;
    }
    return data;
  }
  function showMessage(text, kind=''){ message.textContent = text || ''; message.className = kind; }
  function setConnection(text, good){
    connection.textContent = text;
    connection.style.background = good ? '#14532d' : '#3f1720';
    connection.style.color = good ? '#bbf7d0' : '#fecaca';
  }
  function releaseVisual(){ if(heldButton) heldButton.classList.remove('active'); heldButton = null; }
  async function stopHeld(send=true){
    ++holdGeneration;
    if(!held) return;
    const command = held;
    held = null;
    clearInterval(heartbeatTimer);
    heartbeatTimer = null;
    releaseVisual();
    if(send){ try{ await api(`/api/hold/stop?command=${encodeURIComponent(command)}`,'POST'); }catch(_){ } }
  }
  async function startHeld(command, button){
    if(held === command) return;
    await stopHeld(true);
    const generation = ++holdGeneration;
    try{
      await api(`/api/hold/start?command=${encodeURIComponent(command)}`,'POST');
      if(generation !== holdGeneration){
        try{ await api(`/api/hold/stop?command=${encodeURIComponent(command)}`,'POST'); }catch(_){ }
        return;
      }
      held = command;
      heldButton = button;
      if(button) button.classList.add('active');
      heartbeatTimer = setInterval(() => {
        if(held) api(`/api/heartbeat?command=${encodeURIComponent(held)}`,'POST').catch(() => stopHeld(false));
      }, 300);
    }catch(error){ showMessage(error.message,'error'); }
  }

  function resizeCanvas(){
    const rect = canvas.getBoundingClientRect();
    const dpr = Math.max(1, window.devicePixelRatio || 1);
    const width = Math.max(1, Math.round(rect.width * dpr));
    const height = Math.max(1, Math.round(rect.height * dpr));
    if(canvas.width !== width || canvas.height !== height){ canvas.width = width; canvas.height = height; }
    ctx.setTransform(dpr,0,0,dpr,0,0);
    drawPose();
  }
  function quatRotate(p, v){
    let w=Number(p.w)||0, x=Number(p.qx)||0, y=Number(p.qy)||0, z=Number(p.qz)||0;
    const n=Math.hypot(w,x,y,z);
    if(n<1e-9){w=1;x=y=z=0;}else{w/=n;x/=n;y/=n;z/=n;}
    const tx=2*(y*v.z-z*v.y), ty=2*(z*v.x-x*v.z), tz=2*(x*v.y-y*v.x);
    return {x:v.x+w*tx+(y*tz-z*ty),y:v.y+w*ty+(z*tx-x*tz),z:v.z+w*tz+(x*ty-y*tx)};
  }
  function sceneInfo(){
    const min={x:-3,y:-3,z:0},max={x:3,y:3,z:1.5},center={x:viewCenter.x,y:viewCenter.y,z:viewCenter.z},radius=3.5;
    return {center,radius,min,max};
  }
  const ROOT_JOINT_INDEX=0,GRID_MIN=-3,GRID_MAX=3,GRID_SPAN=GRID_MAX-GRID_MIN,GRID_STEP=.3;
  function wrapGridValue(value){return ((value-GRID_MIN)%GRID_SPAN+GRID_SPAN)%GRID_SPAN+GRID_MIN;}
  function toRobotDisplayPoint(p){return {p:{index:p.index,rawX:Number(p.x)||0,rawY:Number(p.y)||0,rawZ:Number(p.z)||0,w:Number(p.w)||0,qx:-(Number(p.qx)||0),qy:Number(p.qy)||0,qz:-(Number(p.qz)||0)},x:Number(p.x)||0,y:-(Number(p.y)||0),z:Number(p.z)||0};}
  function wrappedPosePoints(source){
    if(!source.length)return[];
    const converted=source.map(toRobotDisplayPoint),root=converted[ROOT_JOINT_INDEX];
    const rootX=root?root.x:0,rootY=root?root.y:0,offsetX=wrapGridValue(rootX)-rootX,offsetY=wrapGridValue(rootY)-rootY;
    return converted.map(item=>({p:item.p,x:item.x+offsetX,y:item.y+offsetY,z:item.z}));
  }
  function makeProject(width,height,center,radius){
    const cy=Math.cos(viewYaw),sy=Math.sin(viewYaw),cp=Math.cos(viewPitch),sp=Math.sin(viewPitch);
    const scale=.84*Math.min(width,height)/(2*radius)*zoom;
    return p=>{
      const dx=p.x-center.x,dy=p.y-center.y,dz=p.z-center.z;
      const hx=cy*dx-sy*dy;
      const hy=sy*dx+cy*dy;
      const vy=-sp*hy+cp*dz;
      const depth=cp*hy+sp*dz;
      return {x:width/2+hx*scale,y:height/2-vy*scale,depth};
    };
  }
  function drawLine(a,b,color,width=2){
    ctx.strokeStyle=color;ctx.lineWidth=width;ctx.beginPath();ctx.moveTo(a.x,a.y);ctx.lineTo(b.x,b.y);ctx.stroke();
  }
  function drawSurface(points,fill,stroke){
    if(!points.length)return;
    ctx.beginPath();ctx.moveTo(points[0].x,points[0].y);
    for(let i=1;i<points.length;++i)ctx.lineTo(points[i].x,points[i].y);
    ctx.closePath();ctx.fillStyle=fill;ctx.fill();ctx.strokeStyle=stroke;ctx.lineWidth=1;ctx.stroke();
  }
  function drawRoom(project,info){
    const {min,max}=info;
    const x0=min.x,x1=max.x,y0=min.y,y1=max.y,floorZ=min.z,topZ=max.z;
    drawSurface([project({x:x0,y:y0,z:floorZ}),project({x:x1,y:y0,z:floorZ}),project({x:x1,y:y1,z:floorZ}),project({x:x0,y:y1,z:floorZ})],'rgba(30,41,59,.38)','rgba(100,116,139,.34)');
    drawSurface([project({x:x0,y:y1,z:floorZ}),project({x:x1,y:y1,z:floorZ}),project({x:x1,y:y1,z:topZ}),project({x:x0,y:y1,z:topZ})],'rgba(15,23,42,.30)','rgba(100,116,139,.30)');
    drawSurface([project({x:x0,y:y0,z:floorZ}),project({x:x0,y:y1,z:floorZ}),project({x:x0,y:y1,z:topZ}),project({x:x0,y:y0,z:topZ})],'rgba(15,23,42,.24)','rgba(100,116,139,.26)');
    for(let x=x0;x<=x1+1e-6;x+=GRID_STEP){drawLine(project({x,y:y0,z:floorZ}),project({x,y:y1,z:floorZ}),'rgba(100,116,139,.34)',1);drawLine(project({x,y:y1,z:floorZ}),project({x,y:y1,z:topZ}),'rgba(100,116,139,.28)',1);}
    for(let y=y0;y<=y1+1e-6;y+=GRID_STEP){drawLine(project({x:x0,y,z:floorZ}),project({x:x1,y,z:floorZ}),'rgba(100,116,139,.34)',1);drawLine(project({x:x0,y,z:floorZ}),project({x:x0,y,z:topZ}),'rgba(100,116,139,.23)',1);}
    for(let z=floorZ;z<=topZ+1e-6;z+=GRID_STEP){drawLine(project({x:x0,y:y1,z}),project({x:x1,y:y1,z}),'rgba(100,116,139,.28)',1);drawLine(project({x:x0,y:y0,z}),project({x:x0,y:y1,z}),'rgba(100,116,139,.23)',1);}
  }
  function drawPose(){
    const rect=canvas.getBoundingClientRect(),w=rect.width,h=rect.height;
    if(w<=1||h<=1)return;
    ctx.clearRect(0,0,w,h);ctx.fillStyle='#080d18';ctx.fillRect(0,0,w,h);
    ctx.fillStyle='#94a3b8';ctx.font='13px system-ui';
    hitTargets=[];
    if(!posePoints.length){ctx.fillText('Waiting for the first pose frame...',18,28);return;}
    const info=sceneInfo(),{center,radius}=info,project=makeProject(w,h,center,radius);
    drawRoom(project,info);
    const axisLen=.1;
    const origin=project({x:0,y:0,z:0});
    drawLine(origin,project({x:3,y:0,z:0}),'#7f1d1d',1);
    drawLine(origin,project({x:0,y:3,z:0}),'#166534',1);
    drawLine(origin,project({x:0,y:0,z:1.5}),'#1e40af',1);
    const displayPoints=wrappedPosePoints(posePoints);
    const ordered=displayPoints.map((item,i)=>({p:item.p,i,x:item.x,y:item.y,z:item.z,screen:project({x:item.x,y:item.y,z:item.z})})).sort((a,b)=>a.screen.depth-b.screen.depth);
    ordered.forEach(item=>{
      const p=item.p,base={x:item.x,y:item.y,z:item.z},s=item.screen;
      if(poseMode===1){
        const axes=[{v:quatRotate(p,{x:axisLen,y:0,z:0}),c:'#ff5b5b'},{v:quatRotate(p,{x:0,y:axisLen,z:0}),c:'#51e37b'},{v:quatRotate(p,{x:0,y:0,z:axisLen}),c:'#5b9cff'}];
        axes.forEach(a=>{const e=project({x:base.x+a.v.x,y:base.y+a.v.y,z:base.z+a.v.z});drawLine(s,e,a.c,2);});
      }else if(xyzVisiblePoints.has(p.index)){
        const fmt=v=>`${v<0?'-':' '}${Math.abs(v).toFixed(3)}`;
        const label=`${fmt(p.rawX)}, ${fmt(p.rawY)}, ${fmt(p.rawZ)}`;
        ctx.font='10px ui-monospace,SFMono-Regular,Menlo,Consolas,monospace';
        const labelX=s.x+7,labelY=s.y-7,labelWidth=ctx.measureText(label).width;
        ctx.fillStyle='#f8fafc';
        ctx.fillText(label,labelX,labelY);
        hitTargets.push({index:p.index,x:s.x,y:s.y,labelLeft:labelX-4,labelRight:labelX+labelWidth+4,labelTop:labelY-13,labelBottom:labelY+5});
      }else{
        ctx.fillStyle='#ff3b3b';
        ctx.beginPath();
        ctx.arc(s.x,s.y,5,0,Math.PI*2);
        ctx.fill();
        hitTargets.push({index:p.index,x:s.x,y:s.y});
      }
    });
    ctx.fillStyle='#94a3b8';ctx.font='12px system-ui';
    ctx.fillText(poseMode===0?'Mode: red dots · click: XYZ · drag: rotate · Shift+drag: pan':'Mode: local orientation axes · drag: rotate · Shift+drag: pan',14,h-14);
  }
  function setPoseMode(mode){
    poseMode=mode?1:0;
    $('poseMode').textContent=poseMode?'Switch to Red Dots':'Switch to Axes';
    drawPose();
  }

  function findClickedPosePoint(clientX,clientY){
    if(poseMode!==0)return null;
    const rect=canvas.getBoundingClientRect(),x=clientX-rect.left,y=clientY-rect.top;
    let best=null,bestDistance=Infinity;
    for(const target of hitTargets){
      if(target.labelLeft!==undefined&&x>=target.labelLeft&&x<=target.labelRight&&y>=target.labelTop&&y<=target.labelBottom)return target.index;
      const dx=x-target.x,dy=y-target.y,distance=Math.hypot(dx,dy);
      if(distance<=12&&distance<bestDistance){best=target.index;bestDistance=distance;}
    }
    return best;
  }

  canvas.addEventListener('pointerdown',e=>{
    if(e.button!==0)return;
    e.preventDefault();
    drag={
      x:e.clientX,y:e.clientY,
      yaw:viewYaw,pitch:viewPitch,
      center:{x:viewCenter.x,y:viewCenter.y,z:viewCenter.z},
      pan:e.shiftKey,
      moved:false
    };
    canvas.setPointerCapture?.(e.pointerId);
  });
  canvas.addEventListener('pointermove',e=>{
    if(!drag)return;
    const dx=e.clientX-drag.x,dy=e.clientY-drag.y;
    if(!drag.moved&&Math.hypot(dx,dy)>4)drag.moved=true;
    if(!drag.moved)return;

    if(drag.pan){
      const rect=canvas.getBoundingClientRect(),info=sceneInfo();
      const scale=.84*Math.min(rect.width,rect.height)/(2*info.radius)*zoom;
      if(scale>1e-9){
        const cy=Math.cos(drag.yaw),sy=Math.sin(drag.yaw),cp=Math.cos(drag.pitch),sp=Math.sin(drag.pitch);
        const right={x:cy,y:-sy,z:0};
        const up={x:-sp*sy,y:-sp*cy,z:cp};
        const horizontal=-dx/scale;
        const vertical=dy/scale;
        viewCenter={
          x:drag.center.x+right.x*horizontal+up.x*vertical,
          y:drag.center.y+right.y*horizontal+up.y*vertical,
          z:drag.center.z+right.z*horizontal+up.z*vertical
        };
      }
    }else{
      viewYaw=drag.yaw-dx*.008;
      viewPitch=Math.max(-1.25,Math.min(1.25,drag.pitch+dy*.008));
    }
    drawPose();
  });
  const endCanvasDrag=e=>{
    if(!drag)return;
    const wasClick=!drag.moved;
    const wasPan=drag.pan;
    if(wasClick&&!wasPan&&e){
      const index=findClickedPosePoint(e.clientX,e.clientY);
      if(index!==null){
        if(xyzVisiblePoints.has(index))xyzVisiblePoints.delete(index);
        else xyzVisiblePoints.add(index);
        drawPose();
      }
    }
    drag=null;
    if(e&&canvas.hasPointerCapture?.(e.pointerId))canvas.releasePointerCapture(e.pointerId);
  };
  canvas.addEventListener('pointerup',endCanvasDrag);
  canvas.addEventListener('pointercancel',e=>{drag=null;if(e&&canvas.hasPointerCapture?.(e.pointerId))canvas.releasePointerCapture(e.pointerId);});
  canvas.addEventListener('lostpointercapture',()=>{drag=null;});
  canvas.addEventListener('wheel',e=>{e.preventDefault();zoom=Math.max(.35,Math.min(10,zoom*Math.exp(-e.deltaY*.001)));drawPose();},{passive:false});
  $('poseMode').addEventListener('click',()=>setPoseMode(!poseMode));
  window.addEventListener('resize',resizeCanvas);

  function renderMotions(items, activeIndex){
    const box = $('motions');
    box.replaceChildren();
    if(!items || !items.length){ box.innerHTML='<div class="sub">No matching motion JSON files loaded</div>'; return; }
    items.forEach(item => {
      const button = document.createElement('button');
      button.type='button'; button.className='motion';
      if(item.index === activeIndex) button.classList.add('active');
      button.textContent = `${item.key}  ${item.name}`;
      const detail = document.createElement('span');
      detail.textContent = `${item.frames} frames · ${Number(item.fps).toFixed(1)} FPS`;
      button.appendChild(detail);
      button.addEventListener('click', async () => {
        await stopHeld(true);
        try{ await api(`/api/motion?index=${item.index}`,'POST'); await refresh(); }
        catch(error){ showMessage(error.message,'error'); }
      });
      box.appendChild(button);
    });
  }
  function applyStatus(s){
    $('robot').textContent=s.robot || '-'; $('topic').textContent=s.topic || '-';
    $('publishMode').textContent=s.publishMode || '-'; $('pointCount').textContent=String(s.pointCount || posePoints.length || 0);
    $('active').textContent=s.active || 'idle';
    $('frames').textContent=`${Number(s.frameIndex)+1} / ${s.frameCount} · published ${s.publishedFrames}`;
    const r=s.root||{}; $('rootX').textContent=Number(r.x||0).toFixed(3); $('rootY').textContent=Number(r.y||0).toFixed(3);
    $('rootZ').textContent=Number(r.z||0).toFixed(3); $('yaw').textContent=(Number(r.yaw||0)*180/Math.PI).toFixed(2)+'°';
    posePoints=Array.isArray(s.points)?s.points:[];$('pointCount').textContent=String(s.pointCount || posePoints.length || 0);drawPose();
    document.querySelectorAll('[data-hold]').forEach(b => b.classList.toggle('active', b.dataset.hold===s.activeCommand));
    renderMotions(s.motions,s.activeMotionIndex);
    setConnection('Connected',true);
  }
  async function refresh(){
    if(polling) return; polling=true;
    try{ const s=await api('/api/status'); applyStatus(s); showMessage(''); }
    catch(error){
      setConnection(error.status===401?'Token Required':'Connection Failed',false);
      showMessage(error.status===401?'Enter the correct access token.':error.message,'error');
    }finally{ polling=false; }
  }

  document.querySelectorAll('[data-hold]').forEach(button => {
    const start = event => { event.preventDefault(); button.setPointerCapture?.(event.pointerId); startHeld(button.dataset.hold,button); };
    button.addEventListener('pointerdown',start);
    button.addEventListener('pointerup',() => stopHeld(true));
    button.addEventListener('pointercancel',() => stopHeld(true));
    button.addEventListener('lostpointercapture',() => stopHeld(true));
  });
  $('stop').addEventListener('click',async()=>{ await stopHeld(false); try{await api('/api/stop','POST');await refresh();}catch(e){showMessage(e.message,'error');} });
  $('reload').addEventListener('click',async()=>{ try{await api('/api/reload','POST');await refresh();showMessage('Motion list rescanned.','ok');}catch(e){showMessage(e.message,'error');} });
  $('applyToken').addEventListener('click',()=>{ token=tokenInput.value.trim(); refresh(); });
  tokenInput.addEventListener('keydown',e=>{if(e.key==='Enter'){token=tokenInput.value.trim();refresh();}});

  document.addEventListener('keydown',e=>{
    if(e.repeat || e.target===tokenInput) return;
    const key=e.key.toLowerCase();
    if(keyMap[key]){e.preventDefault();const button=document.querySelector(`[data-hold="${keyMap[key]}"]`);startHeld(keyMap[key],button);return;}
    if(/^[1-9]$/.test(key)){const buttons=[...document.querySelectorAll('.motion')];buttons[Number(key)-1]?.click();}
    if(key==='0'){e.preventDefault();$('stop').click();}
  });
  document.addEventListener('keyup',e=>{const command=keyMap[e.key.toLowerCase()];if(command&&held===command){e.preventDefault();stopHeld(true);}});
  window.addEventListener('blur',()=>stopHeld(true));
  document.addEventListener('visibilitychange',()=>{if(document.hidden)stopHeld(true);});
  window.addEventListener('pagehide',()=>{if(held)fetch(`/api/hold/stop?command=${encodeURIComponent(held)}`,{method:'POST',headers:headers(),keepalive:true}).catch(()=>{});});

  setPoseMode(0);resizeCanvas();refresh();setInterval(refresh,100);
})();
</script>
</body>
</html>
)HTML";
        return html;
    }

    MotionPublisherController* controller_ = nullptr;
    int listen_fd_ = -1;
    std::string bind_ip_;
    uint16_t port_ = 0;
    std::string token_;
    std::vector<Client> clients_;
    MotionCommand remote_hold_command_ = MotionCommand::None;
    Clock::time_point last_remote_heartbeat_ = Clock::now();
    Clock::time_point last_watchdog_check_ = Clock::now();
};

int main(int argc, char** argv) {
    std::signal(SIGINT, HandleSignal);
    std::signal(SIGTERM, HandleSignal);
    std::signal(SIGPIPE, SIG_IGN);

    // Control-enable defaults. Gamepad stays opt-in so a connected controller
    // cannot unexpectedly move the robot unless --gamepad-control is enabled.
    constexpr bool kDefaultTerminalControlEnabled = true;
    constexpr bool kDefaultGamepadControlEnabled = false;

    constexpr const char* kDefaultTopic = "";
    constexpr bool kDefaultWebControlEnabled = false;

    ProgramOptions opts;
    cxxopts::Options options( "publisher_dds_controls_web", "Terminal + Listener common-gamepad + LAN web motion controller (Qt removed)");
    tools::addCommonRobotOptions(options);

    options.add_options("Control switches") 
        ("terminal-control", "Enable focused terminal stdin keyboard control", cxxopts::value<bool>() ->default_value( kDefaultTerminalControlEnabled ? "true" : "false") ->implicit_value("true")) 
        ("gamepad-control", "Enable Listener common-gamepad callback control", cxxopts::value<bool>() ->default_value( kDefaultGamepadControlEnabled ? "true" : "false") ->implicit_value("true")) 
        ("keyboard-device", "Deprecated and ignored; terminal control reads the focused stdin terminal", cxxopts::value<std::string>()->default_value("")) 
        ("topic", "DDS topic; empty means cfg->mocap_local_topic", cxxopts::value<std::string>() ->default_value(kDefaultTopic)) 
        ("mocap_msg_type", "Publish type: msgV1_15 (MocapUE_Msg/15 points), msgV2_15 (MocapUE_MsgV2/15 points), or msgV2_23 (MocapUE_MsgV2/23-point files)", cxxopts::value<std::string>()->default_value("msgV1_15"))
        ("use-23-for-15", "For msgV1_15/msgV2_15, load 23-point clips and publish selected joints 0,1,2,3,4,5,6,7,8,13,14,15,17,18,19 as 15 points", cxxopts::value<bool>()->default_value("false")->implicit_value("true"))
        ("web-control", "Enable LAN web control", cxxopts::value<bool>() ->default_value( kDefaultWebControlEnabled ? "true" : "false") ->implicit_value("true")) 
        ("web-bind", "Web server bind IPv4 address; overrides cfg->local_control.bind_address", cxxopts::value<std::string>()) 
        ("web-port", "Web server TCP port; overrides cfg->local_control.port", cxxopts::value<int>()) 
        ("web-token", "Web access token; empty disables authentication; overrides cfg->local_control.access_token", cxxopts::value<std::string>());

    const auto result = options.parse(argc, argv);
    if (tools::handleCommonCliFlow(result, options)) return 0;
    if(!tools::getCommonOpts(opts, result)) return -1;

    if (!result.count("config")) {
        FRC_INFO( "[MissingConfig] Use --config to specify the robot configuration file.\n" << options.help());
        return 0;
    }

    const bool terminal_control = result["terminal-control"].as<bool>();
    const bool gamepad_control = result["gamepad-control"].as<bool>();
    const std::string keyboard_device = result["keyboard-device"].as<std::string>();

    const bool web_control = result["web-control"].as<bool>();
    const std::string topic_argument = result["topic"].as<std::string>();
    const std::string mocap_msg_type = result["mocap_msg_type"].as<std::string>();
    const bool use_23_for_15 = result["use-23-for-15"].as<bool>();
    PublishMode publish_mode = PublishMode::Legacy15;
    if (!ParsePublishMode(mocap_msg_type, &publish_mode)) {
        FRC_CRITICAL("[Main] --mocap_msg_type must be one of: msgV1_15, msgV2_15, msgV2_23; current value = " << mocap_msg_type);
        return -1;
    }

    if (use_23_for_15 && publish_mode == PublishMode::V2_23) {
        FRC_WARN("[Main] --use-23-for-15 has no effect with msgV2_23 because all 23 points are already published.");
    }

    const std::string config_name = result["config"].as<std::string>();

    cfg = tools::loadConfig(config_name);
    tools::adjustConfigByOpts(cfg, opts);
    
    if (!cfg) {
        FRC_CRITICAL( "[ConfigLoadFailed] Failed to load configuration: " << config_name);
        return -1;
    }

    auto local_control = cfg->getLocalControlConfig();
    if (result.count("web-bind")) local_control.bind_address = result["web-bind"].as<std::string>();
    if (result.count("web-port")) local_control.port = result["web-port"].as<int>();
    if (result.count("web-token")) local_control.access_token = result["web-token"].as<std::string>();
    if (web_control && (local_control.port <= 0 || local_control.port > 65535)) {
        FRC_CRITICAL("[Main] Web port must be in 1-65535; current value = " << local_control.port);
        return -1;
    }
    if (web_control) {
        in_addr parsed{};
        if (::inet_pton(AF_INET, local_control.bind_address.c_str(), &parsed) != 1) {
            FRC_CRITICAL("[Main] Web bind address is not a valid IPv4 address: " << local_control.bind_address);
            return -1;
        }
    }

    const std::string pose_key = PoseKeyFromRobotName(cfg->robot_name);

    if (pose_key.empty()) {
        FRC_CRITICAL( "[UnsupportedRobot] robot_name=" << cfg->robot_name << "; supported: unitree_g1, wlrobot_o1, " "engine_pm01, kepler_k2, sber_green");
        return -1;
    }

    const std::string selected_topic = topic_argument.empty() ? cfg->mocap_local_topic : topic_argument;

    if (selected_topic.empty()) {
        FRC_CRITICAL( "[TopicConfigError] DDS topic is empty; specify it with --topic or check mocap_local_topic in the configuration file.");
        return -1;
    }

    custom::ChannelFactory::Instance()->Init( cfg->local_mocap_domain_id);
    FRC_INFO("[Main] Initializing Unitree ChannelFactory...");

    unitree::robot::ChannelFactory::Instance()->Init(cfg->domain_id);
    FRC_SUCCESS("[Main] Unitree ChannelFactory initialized.");

    MotionPublisherController controller( cfg, pose_key, selected_topic, publish_mode, use_23_for_15);

    if (!controller.Initialize()) {
        FRC_CRITICAL( "[InitializationFailed] DDS publisher or required motion-file initialization failed; check the terminal output and resources/local_mocap_data/ directory.");
        return -1;
    }

    // ---------------------------------------------------------
    // Web
    // ---------------------------------------------------------
    std::unique_ptr<MotionWebServer> web_server;

    if (web_control) {
        web_server.reset( new MotionWebServer(&controller));
        web_server->SetToken(local_control.access_token);

        if (!web_server->Start( local_control.bind_address, static_cast<uint16_t>(local_control.port))) {
            FRC_CRITICAL( "[WebServerStartFailed] Failed to listen on " << local_control.bind_address << ":" << local_control.port << "; verify that the IP belongs to this host and the port is not already in use.");
            controller.Shutdown();
            return -1;
        }
    } else {
        const std::string message = "[Main] Web control disabled by command-line option.";
        FRC_INFO(message);
    }

    const auto request_quit = [&]() {
        g_running.store(false);
    };

    // ---------------------------------------------------------
    // Terminal keyboard
    // ---------------------------------------------------------
    std::unique_ptr<LinuxKeyboardControl> keyboard;

    if (terminal_control) {
        {
            const std::string message = "[Main] Enabling focused-terminal stdin keyboard control.";
            FRC_INFO(message);
        }

        if (!keyboard_device.empty()) {
            const std::string message = "[Main] --keyboard-device=" + keyboard_device + " ignored; terminal control reads only stdin from the currently focused terminal.";
            FRC_WARN(message);
        }

        keyboard.reset( new LinuxKeyboardControl( &controller, request_quit));

        if (!keyboard->Start()) {
            const std::string message = "[Main] Current stdin cannot be used for terminal keyboard control; terminal control has been disabled automatically while gamepad/Web continue running.";
            FRC_WARN(message);
            keyboard.reset();
        }
    } else {
        const std::string message = "[Main] Terminal keyboard control disabled by command-line option.";
        FRC_INFO(message);
    }

    // ---------------------------------------------------------
    // Robot-specific LowState -> Listener -> CommonGamepad -> motion control
    // ---------------------------------------------------------
    std::shared_ptr<Listener> listener_ = nullptr;
    std::unique_ptr<ListenerGamepadControl> gamepad;
    std::unique_ptr<RobotLowStateGamepadBridge> lowstate_gamepad_bridge;

    if (gamepad_control) {
        FRC_INFO(
            "[Main] Enabling gamepad control: robot-specific LowState -> "
            "Listener::updateGamepadFromLowState -> setGamepadCallback; robot="
            << cfg->robot_name << ".");

        // Important: the same Listener instance is used by both sides:
        // 1) ListenerGamepadControl registers setGamepadCallback on it.
        // 2) RobotLowStateGamepadBridge selects DDS from cfg->robot_name and feeds wireless_remote into it.
        // Therefore every received LowState sample can trigger that callback.
        listener_ = std::make_shared<Listener>(cfg);
        gamepad = std::make_unique<ListenerGamepadControl>(&controller, listener_);

        // Register callback before subscribing, so the first LowState sample is
        // not lost between subscriber startup and callback registration.
        if (!gamepad->Start()) {
            FRC_WARN(
                "[Main] Listener gamepad callback could not be enabled; "
                "terminal/Web continue running.");
            gamepad.reset();
            listener_.reset();
        } else {
            lowstate_gamepad_bridge =
                std::make_unique<RobotLowStateGamepadBridge>(cfg, listener_);

            if (!lowstate_gamepad_bridge->Start()) {
                FRC_WARN(
                    "[Main] Robot LowState gamepad subscriber could not be enabled; "
                    "disabling gamepad control while terminal/Web continue running.");
                lowstate_gamepad_bridge.reset();
                gamepad->Stop();
                gamepad.reset();
                listener_.reset();
            }
        }
    } else {
        FRC_INFO("[Main] Listener gamepad control disabled by command-line option.");
    }

    const bool terminal_active = keyboard != nullptr;
    const bool gamepad_active = gamepad != nullptr;
    const bool web_active = web_server != nullptr;

    {
        std::ostringstream stream;
        stream << "[Main] Active control sources: terminal=" << (terminal_active ? "enabled" : "disabled") << "; gamepad=" << (gamepad_active ? "enabled" : "disabled") << "; web=" << (web_active ? "enabled" : "disabled");
        const std::string message = stream.str();
        FRC_HIGHLIGHT(message);
    }

    {
        std::ostringstream stream;
        stream << "[Main] Runtime options: Topic=" << selected_topic << "; Keyboard=" << (terminal_control ? "focused-stdin" : "disabled") << "; Gamepad=" << (gamepad_control ? "listener-callback" : "disabled") << "; Web=" << (web_control ? local_control.bind_address : "disabled") << ":" << (web_control ? std::to_string(local_control.port) : "-") << "; Token=" << (web_control ? (local_control.access_token.empty() ? "disabled" : "enabled") : "-");
        const std::string message = stream.str();
        FRC_INFO(message);
    }

    if (!terminal_active && !gamepad_active && !web_active) {
        const std::string message = "[Main] Terminal / Gamepad / Web are all unavailable or disabled; the program will only continue publishing idle.";
        FRC_WARN(message);
    }

    // All three input sources and the publisher share the same non-blocking Poll loop.
    while (g_running.load()) {
        controller.Poll();
        if (keyboard) { keyboard->Poll(); }
        if (gamepad) { gamepad->Poll(); }
        if (web_server) { web_server->Poll(); }
        std::this_thread::sleep_for( std::chrono::milliseconds(2));
    }

    // Stop LowState delivery first, then unregister the Listener callback.
    if (lowstate_gamepad_bridge) lowstate_gamepad_bridge->Stop();
    if (gamepad) gamepad->Stop();
    if (keyboard) keyboard->Stop();
    if (web_server) web_server->Stop();

    controller.Shutdown();

    FRC_INFO( "[Main] Exiting terminal/gamepad/web controller; " "total published frames = " << frame_idx);

    return 0;
}