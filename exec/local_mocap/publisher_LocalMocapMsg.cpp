#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <dirent.h>
#include <fstream>
#include <fcntl.h>
#include <functional>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <termios.h>
#include <unistd.h>
#include <utility>
#include <vector>

#include <linux/joystick.h>

#if USE_QT
#include <QApplication>
#include <QByteArray>
#include <QHash>
#include <QHostAddress>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QNetworkInterface>
#include <QCloseEvent>
#include <QDateTime>
#include <QEvent>
#include <QFrame>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QInputDialog>
#include <QKeyEvent>
#include <QLabel>
#include <QMainWindow>
#include <QObject>
#include <QLayoutItem>
#include <QMessageBox>
#include <QMouseEvent>
#include <QPainter>
#include <QPaintEvent>
#include <QPointF>
#include <QPen>
#include <QPushButton>
#include <QPolygonF>
#include <QScrollArea>
#include <QSizePolicy>
#include <QSocketNotifier>
#include <QStatusBar>
#include <QStyle>
#include <QTextDocument>
#include <QStringList>
#include <QTextEdit>
#include <QTimer>
#include <QTcpServer>
#include <QTcpSocket>
#include <QUrl>
#include <QUrlQuery>
#include <QVBoxLayout>
#include <QWheelEvent>
#include <QWidget>
#endif

#include "config/BaseRobotConfig.h"
#include "custom/robot/channel/channel_publisher.hpp"
#include "tasks/utils/mocap/MocapUEMsg.h"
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
    if (robot_name == "green") return "green_27dof";
    return {};
}

constexpr std::size_t kPoseJointCount = 15;
constexpr std::size_t kPoseValuesPerJoint = 7;
constexpr std::size_t kExpectedFrameValueCount = kPoseJointCount * kPoseValuesPerJoint;
constexpr std::size_t kRootJointIndex = 8;
constexpr std::size_t kRootXyzIndex = kRootJointIndex * 3;
constexpr std::size_t kRootWxyzIndex = kRootJointIndex * 4;
constexpr std::size_t kMaxMotionKeys = 9;

using Vec3 = std::array<float, 3>;
using Quat = std::array<float, 4>;  // w, x, y, z

enum class MotionCommand {
    None,
    Forward,
    Backward,
    Left,
    Right,
    LeftRotate,
    RightRotate,
    Motion
};

enum class ControlSource {
    None,
    TerminalKeyboard,
    LogitechGamepad,
#if USE_QT
    QtWindow,
    Web
#endif
};

const char* ControlSourceName(ControlSource source) {
    switch (source) {
        case ControlSource::TerminalKeyboard: return "terminal-keyboard";
        case ControlSource::LogitechGamepad: return "logitech-gamepad";
#if USE_QT
        case ControlSource::QtWindow: return "qt-window";
        case ControlSource::Web: return "web";
#endif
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
    return command == MotionCommand::LeftRotate ||
           command == MotionCommand::RightRotate ||
           command == MotionCommand::Motion;
}

struct MotionClip {
    MotionClip(const std::string& name_, const std::string& relative_path_) : name(name_), relative_path(relative_path_) {}
    std::string name;
    std::string relative_path;
    float fps = 50.0f;
    std::vector<MocapUE_Msg> frames;
};

bool StartsWith(const std::string& value, const std::string& prefix) {
    return value.size() >= prefix.size() &&
           value.compare(0, prefix.size(), prefix) == 0;
}

bool EndsWith(const std::string& value, const std::string& suffix) {
    return value.size() >= suffix.size() &&
           value.compare(value.size() - suffix.size(), suffix.size(), suffix) == 0;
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
        const unsigned char lhs_char =
            static_cast<unsigned char>(lhs[lhs_index]);
        const unsigned char rhs_char =
            static_cast<unsigned char>(rhs[rhs_index]);

        if (std::isdigit(lhs_char) && std::isdigit(rhs_char)) {
            const std::size_t lhs_run_begin = lhs_index;
            const std::size_t rhs_run_begin = rhs_index;

            while (lhs_index < lhs.size() &&
                   std::isdigit(static_cast<unsigned char>(lhs[lhs_index]))) {
                ++lhs_index;
            }
            while (rhs_index < rhs.size() &&
                   std::isdigit(static_cast<unsigned char>(rhs[rhs_index]))) {
                ++rhs_index;
            }

            std::size_t lhs_significant = lhs_run_begin;
            std::size_t rhs_significant = rhs_run_begin;
            while (lhs_significant < lhs_index && lhs[lhs_significant] == '0') {
                ++lhs_significant;
            }
            while (rhs_significant < rhs_index && rhs[rhs_significant] == '0') {
                ++rhs_significant;
            }

            const std::size_t lhs_digits = lhs_index - lhs_significant;
            const std::size_t rhs_digits = rhs_index - rhs_significant;
            if (lhs_digits != rhs_digits) return lhs_digits < rhs_digits;

            const int number_compare = lhs.compare(
                lhs_significant, lhs_digits,
                rhs, rhs_significant, rhs_digits);
            if (number_compare != 0) return number_compare < 0;

            const std::size_t lhs_run_length = lhs_index - lhs_run_begin;
            const std::size_t rhs_run_length = rhs_index - rhs_run_begin;
            if (lhs_run_length != rhs_run_length) {
                return lhs_run_length < rhs_run_length;
            }
            continue;
        }

        const unsigned char lhs_lower =
            static_cast<unsigned char>(std::tolower(lhs_char));
        const unsigned char rhs_lower =
            static_cast<unsigned char>(std::tolower(rhs_char));
        if (lhs_lower != rhs_lower) return lhs_lower < rhs_lower;

        ++lhs_index;
        ++rhs_index;
    }

    if (lhs.size() != rhs.size()) return lhs.size() < rhs.size();
    return lhs < rhs;
}

std::vector<MotionClip> DiscoverMotionClipCandidates(
    const std::string& relative_directory) {
    std::vector<std::string> filenames;
    const std::string absolute_directory = getPath(relative_directory);

    DIR* directory = opendir(absolute_directory.c_str());
    if (directory == nullptr) {
        FRC_ERROR("[Motion] Cannot open directory " << absolute_directory << ": " << std::strerror(errno));
        return {};
    }

    while (dirent* entry = readdir(directory)) {
        const std::string filename(entry->d_name);
        if (filename == "." || filename == "..") continue;
        if (!StartsWith(filename, "motion") || !EndsWith(filename, ".json")) {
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
        const std::string clip_name =
            filename.substr(0, filename.size() - std::string(".json").size());
        candidates.emplace_back(
            clip_name,
            JoinPath(relative_directory, filename));
    }
    return candidates;
}

struct MotionFileSaxHandler : public BaseReaderHandler<UTF8<>, MotionFileSaxHandler> {
    MotionFileSaxHandler(MotionClip* clip_, const std::string& pose_key_) : clip(clip_), pose_key(pose_key_) { frame_values.reserve(kExpectedFrameValueCount); }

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
        if (frame_values.size() != kExpectedFrameValueCount) {
            valid = false;
            error_message = "invalid " + pose_key + " frame size: expected 105 values (15 groups x 7), got " + std::to_string(frame_values.size());
            return false;
        }

        MocapUE_Msg message{};
        const std::size_t joint_count = kPoseJointCount;
        const std::size_t xyz_required = joint_count * 3;
        const std::size_t wxyz_required = joint_count * 4;
        const std::size_t xyz_capacity = sizeof(message.xyz) / sizeof(message.xyz[0]);
        const std::size_t wxyz_capacity = sizeof(message.wxyz) / sizeof(message.wxyz[0]);

        if (xyz_capacity < xyz_required || wxyz_capacity < wxyz_required) {
            valid = false;
            error_message = "MocapUE_Msg capacity is too small for " + pose_key + ": xyz " + std::to_string(xyz_required) + "/" + std::to_string(xyz_capacity) + ", wxyz " + std::to_string(wxyz_required) + "/" + std::to_string(wxyz_capacity);
            return false;
        }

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

bool LoadMotionClip(MotionClip& clip, const std::string& pose_key) {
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
    MotionFileSaxHandler handler(&clip, pose_key);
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

bool LoadOptionalMotionClip(MotionClip& clip, const std::string& pose_key) {
    const std::string absolute_path = getPath(clip.relative_path);
    std::ifstream input(absolute_path);
    if (!input.is_open()) {
        clip.frames.clear();
        FRC_WARN("[Load] Optional clip not found; disabling key for " << clip.name << ": " << clip.relative_path);
        return false;
    }
    input.close();

    if (!LoadMotionClip(clip, pose_key)) {
        clip.frames.clear();
        FRC_WARN("[Load] Optional clip is invalid; disabling key for " << clip.name << ": " << clip.relative_path);
        return false;
    }
    return true;
}

std::vector<MotionClip> LoadMotionClips(
    const std::string& relative_directory,
    const std::string& pose_key) {
    std::vector<MotionClip> candidates =
        DiscoverMotionClipCandidates(relative_directory);
    const std::size_t discovered_count = candidates.size();

    std::vector<MotionClip> motions;
    motions.reserve(std::min(discovered_count, kMaxMotionKeys));

    std::size_t ignored_candidate_count = 0;
    for (MotionClip& candidate : candidates) {
        if (motions.size() >= kMaxMotionKeys) {
            ++ignored_candidate_count;
            continue;
        }
        if (!LoadOptionalMotionClip(candidate, pose_key)) continue;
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

Vec3 RootXyz(const MocapUE_Msg& frame) {
    return {frame.xyz[kRootXyzIndex], frame.xyz[kRootXyzIndex + 1], frame.xyz[kRootXyzIndex + 2]};
}

Quat RootWxyz(const MocapUE_Msg& frame) {
    return {
        frame.wxyz[kRootWxyzIndex],
        frame.wxyz[kRootWxyzIndex + 1],
        frame.wxyz[kRootWxyzIndex + 2],
        frame.wxyz[kRootWxyzIndex + 3]
    };
}

Quat NormalizeQuaternion(const Quat& q) {
    const double norm_squared =
        static_cast<double>(q[0]) * q[0] +
        static_cast<double>(q[1]) * q[1] +
        static_cast<double>(q[2]) * q[2] +
        static_cast<double>(q[3]) * q[3];
    if (norm_squared <= 1.0e-12) return {1.0f, 0.0f, 0.0f, 0.0f};

    const float inverse_norm = static_cast<float>(1.0 / std::sqrt(norm_squared));
    return {
        q[0] * inverse_norm,
        q[1] * inverse_norm,
        q[2] * inverse_norm,
        q[3] * inverse_norm
    };
}

Quat MultiplyQuaternion(const Quat& lhs, const Quat& rhs) {
    return NormalizeQuaternion({
        lhs[0] * rhs[0] - lhs[1] * rhs[1] - lhs[2] * rhs[2] - lhs[3] * rhs[3],
        lhs[0] * rhs[1] + lhs[1] * rhs[0] + lhs[2] * rhs[3] - lhs[3] * rhs[2],
        lhs[0] * rhs[2] - lhs[1] * rhs[3] + lhs[2] * rhs[0] + lhs[3] * rhs[1],
        lhs[0] * rhs[3] + lhs[1] * rhs[2] - lhs[2] * rhs[1] + lhs[3] * rhs[0]
    });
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
    return {
        cosine * value[0] - sine * value[1],
        sine * value[0] + cosine * value[1],
        value[2]
    };
}

struct RootPlacement {
    Vec3 target_root_xyz{};
    Vec3 clip_first_root_xyz{};
    float target_root_robot_yaw = 0.0f;
    float global_robot_yaw_delta = 0.0f;
    bool allow_clip_to_update_root_yaw = false;
};

RootPlacement BuildRootPlacement(
    const Vec3& saved_root_xyz,
    float maintained_root_robot_yaw,
    const MocapUE_Msg& first_frame,
    const std::string& robot_name,
    bool allow_clip_to_update_root_yaw) {
    RootPlacement placement;
    placement.target_root_xyz = saved_root_xyz;
    placement.clip_first_root_xyz = RootXyz(first_frame);
    placement.target_root_robot_yaw = maintained_root_robot_yaw;
    const float first_root_robot_yaw =
        RobotYawFromMocapQuaternion(RootWxyz(first_frame), robot_name);
    placement.global_robot_yaw_delta =
        NormalizeAngle(maintained_root_robot_yaw - first_root_robot_yaw);
    placement.allow_clip_to_update_root_yaw = allow_clip_to_update_root_yaw;
    return placement;
}

void ApplyRootPlacementToAllJoints(
    MocapUE_Msg& message,
    const RootPlacement& placement,
    const std::string& robot_name) {
    const Vec3 target_root_robot =
        MocapPositionToRobot(placement.target_root_xyz, robot_name);
    const Vec3 first_root_robot =
        MocapPositionToRobot(placement.clip_first_root_xyz, robot_name);
    const Quat global_yaw_delta_robot =
        RobotYawQuaternion(placement.global_robot_yaw_delta);

    for (std::size_t joint = 0; joint < kPoseJointCount; ++joint) {
        const std::size_t xyz = joint * 3;
        const Vec3 original_position_mocap = {
            message.xyz[xyz],
            message.xyz[xyz + 1],
            message.xyz[xyz + 2]
        };
        const Vec3 original_position_robot =
            MocapPositionToRobot(original_position_mocap, robot_name);
        const Vec3 relative_to_first_root_robot = {
            original_position_robot[0] - first_root_robot[0],
            original_position_robot[1] - first_root_robot[1],
            original_position_robot[2] - first_root_robot[2]
        };
        const Vec3 rotated_relative_robot =
            RotateRobotVectorByYaw(
                relative_to_first_root_robot,
                placement.global_robot_yaw_delta);
        const Vec3 output_position_robot = {
            target_root_robot[0] + rotated_relative_robot[0],
            target_root_robot[1] + rotated_relative_robot[1],
            target_root_robot[2] + rotated_relative_robot[2]
        };
        const Vec3 output_position_mocap =
            RobotPositionToMocap(output_position_robot, robot_name);
        message.xyz[xyz] = output_position_mocap[0];
        message.xyz[xyz + 1] = output_position_mocap[1];
        message.xyz[xyz + 2] = output_position_mocap[2];

        const std::size_t wxyz = joint * 4;
        const Quat original_orientation = {
            message.wxyz[wxyz],
            message.wxyz[wxyz + 1],
            message.wxyz[wxyz + 2],
            message.wxyz[wxyz + 3]
        };
        const Quat original_orientation_robot =
            MocapQuaternionToRobot(original_orientation, robot_name);

        Quat orientation_yaw_delta_robot = global_yaw_delta_robot;
        if (joint == kRootJointIndex &&
            !placement.allow_clip_to_update_root_yaw) {
            // W/A/S/D and idle may use the maintained heading, but their source
            // animation is not allowed to alter it. Cancel the current frame's
            // root yaw exactly, while preserving that frame's roll and pitch.
            const float current_frame_root_yaw =
                YawFromRobotQuaternion(original_orientation_robot);
            const float root_lock_delta = NormalizeAngle(
                placement.target_root_robot_yaw - current_frame_root_yaw);
            orientation_yaw_delta_robot = RobotYawQuaternion(root_lock_delta);
        }

        // Every pose is placed in the already maintained world heading. Only
        // Q/E and motion are permitted to let the root yaw evolve and later
        // write a new maintained heading back to the state.
        const Quat output_orientation_robot =
            MultiplyQuaternion(
                orientation_yaw_delta_robot,
                original_orientation_robot);
        const Quat output_orientation_mocap =
            RobotQuaternionToMocap(output_orientation_robot, robot_name);
        message.wxyz[wxyz] = output_orientation_mocap[0];
        message.wxyz[wxyz + 1] = output_orientation_mocap[1];
        message.wxyz[wxyz + 2] = output_orientation_mocap[2];
        message.wxyz[wxyz + 3] = output_orientation_mocap[3];
    }
}

void PublishFrame(
    const MocapUE_Msg& stored_frame,
    float fps,
    const RootPlacement& placement,
    const std::string& robot_name,
    custom::ChannelPublisher<MocapUE_Msg>& pub,
    int& timestamp,
    Vec3& published_root_xyz,
    float& published_root_robot_yaw,
    MocapUE_Msg& published_frame) {
    MocapUE_Msg message = stored_frame;
    ApplyRootPlacementToAllJoints(message, placement, robot_name);
    published_root_xyz = RootXyz(message);
    published_root_robot_yaw =
        RobotYawFromMocapQuaternion(RootWxyz(message), robot_name);
    message.timestamp = ++timestamp;
    message.fps = fps;
    published_frame = message;
    pub.Write(message);
    ++frame_idx;
}

const MotionClip* SelectClip(
    MotionCommand command,
    int active_motion_index,
    const MotionClip& forward,
    const MotionClip& backward,
    const MotionClip& left,
    const MotionClip& right,
    const MotionClip& left_rotate,
    const MotionClip& right_rotate,
    const std::vector<MotionClip>& motions) {
    switch (command) {
        case MotionCommand::Forward: return &forward;
        case MotionCommand::Backward: return &backward;
        case MotionCommand::Left: return &left;
        case MotionCommand::Right: return &right;
        case MotionCommand::LeftRotate: return &left_rotate;
        case MotionCommand::RightRotate: return &right_rotate;
        case MotionCommand::Motion: {
            if (active_motion_index < 0) return nullptr;
            const std::size_t index =
                static_cast<std::size_t>(active_motion_index);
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
#if USE_QT
    using LogCallback = std::function<void(const QString&)>;
#endif

    MotionPublisherController(
        const std::shared_ptr<BaseRobotConfig>& config,
        std::string pose_key,
        std::string topic_name)
        : config_(config),
          pose_key_(std::move(pose_key)),
          topic_name_(std::move(topic_name)) {}

    bool Initialize() {
        if (!config_) {
            const std::string message = "[Controller] 初始化失败：机器人配置为空。";
            FRC_CRITICAL(message);
            AppendUiLog(message);
            return false;
        }

        publisher_.reset(new custom::ChannelPublisher<MocapUE_Msg>(
            topic_name_.c_str(), &MocapUE_Msg_desc));
        publisher_->InitChannel();

        bool load_ok = true;
        load_ok &= LoadMotionClip(idle_, pose_key_);
        load_ok &= LoadMotionClip(forward_, pose_key_);
        load_ok &= LoadMotionClip(backward_, pose_key_);
        load_ok &= LoadMotionClip(left_, pose_key_);
        load_ok &= LoadMotionClip(right_, pose_key_);
        load_ok &= LoadMotionClip(left_rotate_, pose_key_);
        load_ok &= LoadMotionClip(right_rotate_, pose_key_);
        if (!load_ok) {
            const std::string message = "[Controller] 初始化失败：一个或多个必需动作文件加载失败。";
            FRC_CRITICAL(message);
            AppendUiLog(message);
            return false;
        }

        motions_ = LoadMotionClips("resources/local_mocap_data", pose_key_);

        saved_root_xyz_ = RootXyz(idle_.frames.front());
        maintained_root_robot_yaw_ = RobotYawFromMocapQuaternion(
            RootWxyz(idle_.frames.front()), config_->robot_name);
        last_published_root_xyz_ = saved_root_xyz_;
        last_published_root_robot_yaw_ = maintained_root_robot_yaw_;
        active_placement_ = BuildRootPlacement(
            saved_root_xyz_, maintained_root_robot_yaw_,
            idle_.frames.front(), config_->robot_name, false);
        last_published_frame_ = idle_.frames.front();
        ApplyRootPlacementToAllJoints(
            last_published_frame_, active_placement_, config_->robot_name);
        last_published_frame_.timestamp = timestamp_;
        last_published_frame_.fps = idle_.fps;

        initialized_ = true;
        {
            const std::string message = "[Controller] 已连接 Topic：" + topic_name_;
            FRC_SUCCESS(message);
            AppendUiLog(message);
        }
        {
            const std::string message = "[Controller] 机器人：" + config_->robot_name + "；Pose key：" + pose_key_;
            FRC_INFO(message);
            AppendUiLog(message);
        }
        {
            std::ostringstream stream;
            stream << "[Controller] 已加载 " << motions_.size()
                   << " 个有效的 motion*.json 文件，映射到数字键 1-" << motions_.size() << "。";
            const std::string message = stream.str();
            if (motions_.empty()) FRC_WARN(message); else FRC_SUCCESS(message);
            AppendUiLog(message);
        }
        {
            const std::string message = "[Controller] 控制器已启动，当前持续发布 idle.json 第一帧。";
            FRC_SUCCESS(message);
            AppendUiLog(message);
        }

        NotifyMotionsChanged();
        NotifyStatus();
        ScheduleNextFrame(0);
        return true;
    }

    // Qt 关闭时由 main() 的普通循环调用；Qt 打开时由 QTimer 驱动调用。
    void Poll() {
        if (!initialized_ || !publish_scheduled_) return;
        const auto now = Clock::now();
        if (now < next_publish_time_) return;
        publish_scheduled_ = false;
        PublishNextFrame();
    }

#if USE_QT
    void SetLogCallback(LogCallback callback) {
        if (!callback) {
            log_callback_ = nullptr;
            return;
        }
        log_callback_ = [callback = std::move(callback)](const std::string& message) {
            callback(QString::fromStdString(message));
        };
        for (const std::string& line : log_history_) log_callback_(line);
    }
#endif

    void SetStatusCallback(StatusCallback callback) {
        status_callback_ = std::move(callback);
        NotifyStatus();
    }

    void SetMotionsChangedCallback(MotionsChangedCallback callback) {
        motions_changed_callback_ = std::move(callback);
        NotifyMotionsChanged();
    }

    void AppendUiLog(const std::string& message) {
        log_history_.push_back(message);
        while (log_history_.size() > 500) log_history_.pop_front();
        if (log_callback_) log_callback_(message);
    }

#if USE_QT
    void AppendUiLog(const QString& message) { AppendUiLog(message.toStdString()); }
#endif

    void StartHoldCommand(MotionCommand command, ControlSource source) {
        if (!initialized_ || source == ControlSource::None ||
            command == MotionCommand::None || command == MotionCommand::Motion) {
            return;
        }
        if (active_command_ == command && active_control_source_ == source) return;
        TransitionTo(command, -1, source);
    }

    void StopHoldCommand(MotionCommand command, ControlSource source) {
        if (!initialized_ || source == ControlSource::None) return;
        if (active_command_ == command && active_control_source_ == source &&
            !IsOneShotCommand(active_command_)) {
            TransitionTo(MotionCommand::None, -1, source);
            return;
        }
        if (active_command_ != MotionCommand::None && active_control_source_ != source) {
            std::ostringstream stream;
            stream << "[Control] 忽略停止请求：来源=" << ControlSourceName(source)
                   << "；当前控制来源=" << ControlSourceName(active_control_source_)
                   << "；当前动作=" << ActiveClipNameString();
            const std::string message = stream.str();
            DBG_INFO(message);
            AppendUiLog(message);
        }
    }

    void PlayMotion(std::size_t index, ControlSource source) {
        if (!initialized_ || source == ControlSource::None) return;
        if (index >= motions_.size()) {
            std::ostringstream stream;
            stream << "[Control] Motion 请求无效：来源=" << ControlSourceName(source)
                   << "；index=" << index << "；可用数量=" << motions_.size();
            const std::string message = stream.str();
            FRC_WARN(message);
            AppendUiLog(message);
            return;
        }
        TransitionTo(MotionCommand::Motion, static_cast<int>(index), source);
    }

    void StopActiveMotion(ControlSource source) {
        if (!initialized_ || source == ControlSource::None) return;
        if (active_command_ == MotionCommand::Motion) {
            TransitionTo(MotionCommand::None, -1, source);
        } else {
            const std::string message = std::string("[Control] 停止 Motion 请求：来源=") +
                ControlSourceName(source) + "；当前没有一次性 Motion 在播放";
            DBG_INFO(message);
            AppendUiLog(message);
        }
    }

    void StopAll(ControlSource source = ControlSource::None) {
        if (!initialized_) return;
        if (active_command_ == MotionCommand::None) {
            if (source != ControlSource::None) {
                const std::string message = std::string("[Control] 全部停止：来源=") +
                    ControlSourceName(source) + "；当前已是 idle";
                DBG_INFO(message);
                AppendUiLog(message);
            }
            return;
        }
        TransitionTo(MotionCommand::None, -1, source);
    }

    void ReloadMotions(ControlSource source = ControlSource::None) {
        if (!initialized_) return;
        StopAll(source);
        motions_ = LoadMotionClips("resources/local_mocap_data", pose_key_);
        std::ostringstream stream;
        stream << "[Control] 重新扫描 Motion：来源="
               << (source == ControlSource::None ? "system" : ControlSourceName(source))
               << "；加载了 " << motions_.size() << " 个有效 motion*.json 文件";
        const std::string message = stream.str();
        if (motions_.empty()) FRC_WARN(message); else FRC_SUCCESS(message);
        AppendUiLog(message);
        NotifyMotionsChanged();
        NotifyStatus();
    }

    void Shutdown() {
        if (!initialized_) return;
        initialized_ = false;
        publish_scheduled_ = false;
        const std::string message = "[Controller] 发布控制器已停止。";
        FRC_INFO(message);
        AppendUiLog(message);
    }

    std::size_t MotionCount() const { return motions_.size(); }
    const MotionClip* MotionAt(std::size_t index) const {
        return index < motions_.size() ? &motions_[index] : nullptr;
    }

    MotionCommand ActiveCommand() const { return active_command_; }
    ControlSource ActiveControlSource() const { return active_control_source_; }
    int ActiveMotionIndex() const { return active_motion_index_; }
    int TotalPublishedFrames() const { return frame_idx; }
    int Timestamp() const { return timestamp_; }
    std::size_t CurrentFrameIndex() const { return motion_frame_index_; }
    const Vec3& PublishedRootXyz() const { return last_published_root_xyz_; }
    float PublishedRootYaw() const { return last_published_root_robot_yaw_; }
    const MocapUE_Msg& PublishedFrame() const { return last_published_frame_; }
    const std::string& TopicName() const { return topic_name_; }
    const std::string& PoseKey() const { return pose_key_; }
    const std::string& RobotName() const { return config_->robot_name; }

#if USE_QT
    QString ActiveClipName() const { return QString::fromStdString(ActiveClipNameString()); }
#endif

    std::size_t ActiveClipFrameCount() const {
        const MotionClip* clip = ActiveClip();
        return clip ? clip->frames.size() : 1U;
    }

private:
    using Clock = std::chrono::steady_clock;

    const MotionClip* ActiveClip() const {
        return SelectClip(
            active_command_, active_motion_index_,
            forward_, backward_, left_, right_,
            left_rotate_, right_rotate_, motions_);
    }

    std::string ActiveClipNameString() const {
        const MotionClip* clip = ActiveClip();
        return clip ? clip->name : std::string("idle");
    }

    void TransitionTo(MotionCommand command, int motion_index, ControlSource source) {
        if (!initialized_) return;

        const MotionCommand previous_command = active_command_;
        const ControlSource previous_source = active_control_source_;
        const std::string previous_clip = ActiveClipNameString();

        saved_root_xyz_ = last_published_root_xyz_;
        if (ShouldUpdateMaintainedRootYaw(last_published_command_)) {
            maintained_root_robot_yaw_ = last_published_root_robot_yaw_;
        }

        active_command_ = command;
        active_control_source_ = command == MotionCommand::None ? ControlSource::None : source;
        active_motion_index_ = command == MotionCommand::Motion ? motion_index : -1;
        motion_frame_index_ = 0;

        if (active_command_ == MotionCommand::None) {
            std::ostringstream stream;
            stream << std::fixed << std::setprecision(3)
                   << "[Control] 停止动作：触发来源="
                   << (source == ControlSource::None ? "system" : ControlSourceName(source))
                   << "；原来源=" << ControlSourceName(previous_source)
                   << "；原动作=" << previous_clip
                   << "；进入 idle；Root=(" << saved_root_xyz_[0] << ", "
                   << saved_root_xyz_[1] << ", " << saved_root_xyz_[2]
                   << ")；Yaw=" << maintained_root_robot_yaw_;
            const std::string message = stream.str();
            FRC_INFO(message);
            AppendUiLog(message);
        } else {
            const MotionClip* clip = ActiveClip();
            if (clip == nullptr || clip->frames.empty()) {
                std::ostringstream stream;
                stream << "[Control] 请求动作不可用：来源=" << ControlSourceName(source)
                       << "；command=" << CommandName(command) << "；已回到 idle";
                const std::string message = stream.str();
                FRC_ERROR(message);
                AppendUiLog(message);
                active_command_ = MotionCommand::None;
                active_control_source_ = ControlSource::None;
                active_motion_index_ = -1;
            } else {
                const bool allow_yaw_update = ShouldUpdateMaintainedRootYaw(active_command_);
                active_placement_ = BuildRootPlacement(
                    saved_root_xyz_, maintained_root_robot_yaw_,
                    clip->frames.front(), config_->robot_name, allow_yaw_update);
                if (previous_command != MotionCommand::None && previous_source != source) {
                    std::ostringstream stream;
                    stream << "[Control] 控制权接管：" << ControlSourceName(previous_source)
                           << " -> " << ControlSourceName(source) << "；原动作=" << previous_clip;
                    const std::string message = stream.str();
                    FRC_HIGHLIGHT(message);
                    AppendUiLog(message);
                }
                std::ostringstream stream;
                stream << std::fixed << std::setprecision(2)
                       << "[Control] 开始动作：来源=" << ControlSourceName(active_control_source_)
                       << "；command=" << CommandName(active_command_)
                       << "；clip=" << clip->name << "；FPS=" << clip->fps
                       << "；Frames=" << clip->frames.size();
                const std::string message = stream.str();
                FRC_INFO(message);
                AppendUiLog(message);
            }
        }

        NotifyStatus();
        ScheduleNextFrame(0);
    }

    void PublishNextFrame() {
        if (!initialized_ || !publisher_) return;

        const MotionClip* active_clip = ActiveClip();
        if (active_clip == nullptr) {
            const RootPlacement idle_placement = BuildRootPlacement(
                saved_root_xyz_, maintained_root_robot_yaw_,
                idle_.frames.front(), config_->robot_name, false);
            PublishFrame(
                idle_.frames.front(), idle_.fps, idle_placement,
                config_->robot_name, *publisher_, timestamp_,
                last_published_root_xyz_, last_published_root_robot_yaw_,
                last_published_frame_);
            last_published_command_ = MotionCommand::None;
            NotifyStatus();
            ScheduleFromFps(idle_.fps);
            return;
        }

        if (motion_frame_index_ >= active_clip->frames.size()) motion_frame_index_ = 0;

        PublishFrame(
            active_clip->frames[motion_frame_index_], active_clip->fps,
            active_placement_, config_->robot_name, *publisher_, timestamp_,
            last_published_root_xyz_, last_published_root_robot_yaw_,
            last_published_frame_);
        last_published_command_ = active_command_;

        ++motion_frame_index_;
        if (motion_frame_index_ >= active_clip->frames.size()) {
            saved_root_xyz_ = last_published_root_xyz_;
            if (ShouldUpdateMaintainedRootYaw(active_command_)) {
                maintained_root_robot_yaw_ = last_published_root_robot_yaw_;
            }
            motion_frame_index_ = 0;

            if (IsOneShotCommand(active_command_)) {
                std::ostringstream stream;
                stream << "[Control] Motion 播放完成：来源=" << ControlSourceName(active_control_source_)
                       << "；clip=" << active_clip->name << "；进入 idle";
                const std::string message = stream.str();
                FRC_SUCCESS(message);
                AppendUiLog(message);
                active_command_ = MotionCommand::None;
                active_control_source_ = ControlSource::None;
                active_motion_index_ = -1;
            } else {
                active_placement_ = BuildRootPlacement(
                    saved_root_xyz_, maintained_root_robot_yaw_,
                    active_clip->frames.front(), config_->robot_name,
                    ShouldUpdateMaintainedRootYaw(active_command_));
            }
        }

        NotifyStatus();
        ScheduleFromFps(active_clip->fps);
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

    void NotifyStatus() {
        if (status_callback_) status_callback_();
    }

    void NotifyMotionsChanged() {
        if (motions_changed_callback_) motions_changed_callback_();
    }

    std::shared_ptr<BaseRobotConfig> config_;
    std::string pose_key_;
    std::string topic_name_;
    std::unique_ptr<custom::ChannelPublisher<MocapUE_Msg>> publisher_;

    MotionClip idle_{"idle", "resources/local_mocap_data/idle.json"};
    MotionClip forward_{"forward", "resources/local_mocap_data/foward.json"};
    MotionClip backward_{"back", "resources/local_mocap_data/back.json"};
    MotionClip left_{"left", "resources/local_mocap_data/left.json"};
    MotionClip right_{"right", "resources/local_mocap_data/right.json"};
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
    std::size_t motion_frame_index_ = 0;

    Vec3 saved_root_xyz_{};
    float maintained_root_robot_yaw_ = 0.0f;
    Vec3 last_published_root_xyz_{};
    float last_published_root_robot_yaw_ = 0.0f;
    MocapUE_Msg last_published_frame_{};
    RootPlacement active_placement_{};

    std::deque<std::string> log_history_;
    std::function<void(const std::string&)> log_callback_;
    StatusCallback status_callback_;
    MotionsChangedCallback motions_changed_callback_;
};

class LinuxKeyboardControl {
public:
    LinuxKeyboardControl(
        MotionPublisherController* controller,
        std::function<void()> quit_callback)
        : controller_(controller), quit_callback_(std::move(quit_callback)) {}

    ~LinuxKeyboardControl() { Stop(); }

    bool Start() {
        if (started_) return true;
        if (!isatty(STDIN_FILENO)) {
            const std::string message = "[TerminalKeyboard] stdin 不是交互式终端，终端键盘控制已自动取消。请在真实终端内直接启动程序。";
            FRC_WARN(message); controller_->AppendUiLog(message); return false;
        }
        if (tcgetattr(STDIN_FILENO, &original_termios_) != 0) {
            const std::string message = std::string("[TerminalKeyboard] 读取终端属性失败：") + std::strerror(errno) + "；终端键盘控制已自动取消。";
            FRC_ERROR(message); controller_->AppendUiLog(message); return false;
        }
        original_flags_ = fcntl(STDIN_FILENO, F_GETFL, 0);
        if (original_flags_ < 0) {
            const std::string message = std::string("[TerminalKeyboard] 读取 stdin 状态失败：") + std::strerror(errno) + "；终端键盘控制已自动取消。";
            FRC_ERROR(message); controller_->AppendUiLog(message); return false;
        }
        termios raw = original_termios_;
        raw.c_lflag &= static_cast<tcflag_t>(~(ICANON | ECHO));
        raw.c_cc[VMIN] = 1;
        raw.c_cc[VTIME] = 0;
        if (tcsetattr(STDIN_FILENO, TCSANOW, &raw) != 0) {
            const std::string message = std::string("[TerminalKeyboard] 设置终端无回显模式失败：") + std::strerror(errno) + "；终端键盘控制已自动取消。";
            FRC_ERROR(message); controller_->AppendUiLog(message); return false;
        }
        termios_changed_ = true;
        if (fcntl(STDIN_FILENO, F_SETFL, original_flags_ | O_NONBLOCK) != 0) {
            RestoreTerminal();
            const std::string message = std::string("[TerminalKeyboard] 设置 stdin 非阻塞模式失败：") + std::strerror(errno) + "；终端键盘控制已自动取消。";
            FRC_ERROR(message); controller_->AppendUiLog(message); return false;
        }
        started_ = true;
        {
            const std::string message = "[TerminalKeyboard] 已启用当前终端 stdin 控制；只有该终端获得输入焦点时按键才生效。";
            FRC_SUCCESS(message); controller_->AppendUiLog(message);
        }
        {
            const std::string message = "[TerminalKeyboard] 已关闭终端按键回显；W/A/S/D 移动，Q/E 旋转，1-9 播放 motion，0 或空格停止，Esc 退出。";
            FRC_HIGHLIGHT(message); controller_->AppendUiLog(message);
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
        if (active_hold_ != MotionCommand::None && controller_ &&
            controller_->ActiveControlSource() == ControlSource::TerminalKeyboard) {
            controller_->StopHoldCommand(active_hold_, ControlSource::TerminalKeyboard);
        }
        active_hold_ = MotionCommand::None;
        hold_pending_ = false;
        escape_pending_ = false;
        RestoreTerminal();
        input_buffer_.clear();
        started_ = false;
        if (was_started && controller_) {
            const std::string message = "[TerminalKeyboard] 控制已关闭，终端回显和输入模式已恢复。";
            FRC_INFO(message); controller_->AppendUiLog(message);
        }
    }

private:
    using Clock = std::chrono::steady_clock;
    static constexpr int kInitialHoldTimeoutMs = 650;
    static constexpr int kRepeatHoldTimeoutMs = 220;
    static constexpr int kRepeatDetectionMs = 350;

    static std::int64_t NowMs() {
        return std::chrono::duration_cast<std::chrono::milliseconds>(
            Clock::now().time_since_epoch()).count();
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
        const std::string message = "[TerminalKeyboard] " + reason + "；终端键盘控制已自动取消，其他控制方式继续运行。";
        FRC_WARN(message); controller_->AppendUiLog(message);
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
                input_buffer_.append(bytes, static_cast<std::size_t>(count));
                ProcessInputBuffer();
                continue;
            }
            if (count < 0 && errno == EINTR) continue;
            if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return;
            if (count == 0) return;
            DisableAfterReadFailure(std::string("stdin 读取失败：") + std::strerror(errno));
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
            if (input_buffer_.size() >= 3 && input_buffer_[1] == '[') {
                const char code = input_buffer_[2];
                input_buffer_.erase(0, 3);
                escape_pending_ = false;
                if (code == 'A') StartOrRefreshHold(MotionCommand::Forward);
                else if (code == 'B') StartOrRefreshHold(MotionCommand::Backward);
                else if (code == 'C') StartOrRefreshHold(MotionCommand::Right);
                else if (code == 'D') StartOrRefreshHold(MotionCommand::Left);
                continue;
            }
            if (input_buffer_.size() >= 2 && input_buffer_[1] != '[') {
                input_buffer_.erase(0, 1);
                escape_pending_ = false;
                RequestQuit();
                continue;
            }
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
        const char key = static_cast<char>(std::tolower(static_cast<unsigned char>(value)));
        if (key == 'w') { StartOrRefreshHold(MotionCommand::Forward); return; }
        if (key == 's') { StartOrRefreshHold(MotionCommand::Backward); return; }
        if (key == 'a') { StartOrRefreshHold(MotionCommand::Left); return; }
        if (key == 'd') { StartOrRefreshHold(MotionCommand::Right); return; }
        if (key == 'q') { StartOrRefreshHold(MotionCommand::LeftRotate); return; }
        if (key == 'e') { StartOrRefreshHold(MotionCommand::RightRotate); return; }
        if (key >= '1' && key <= '9') {
            StopHeldCommand();
            controller_->PlayMotion(static_cast<std::size_t>(key - '1'), ControlSource::TerminalKeyboard);
            return;
        }
        if (key == '0' || key == ' ') {
            StopHeldCommand();
            controller_->StopAll(ControlSource::TerminalKeyboard);
        }
    }

    void StartOrRefreshHold(MotionCommand command) {
        const std::int64_t now = NowMs();
        const bool repeated = active_hold_ == command && last_key_time_ms_ > 0 &&
            now - last_key_time_ms_ <= kRepeatDetectionMs;
        if (active_hold_ != command) {
            if (active_hold_ != MotionCommand::None) {
                controller_->StopHoldCommand(active_hold_, ControlSource::TerminalKeyboard);
            }
            active_hold_ = command;
            controller_->StartHoldCommand(command, ControlSource::TerminalKeyboard);
        }
        last_key_time_ms_ = now;
        hold_pending_ = true;
        hold_deadline_ = Clock::now() + std::chrono::milliseconds(
            repeated ? kRepeatHoldTimeoutMs : kInitialHoldTimeoutMs);
    }

    void StopHeldCommand() {
        if (active_hold_ == MotionCommand::None) return;
        const MotionCommand previous = active_hold_;
        active_hold_ = MotionCommand::None;
        last_key_time_ms_ = 0;
        hold_pending_ = false;
        controller_->StopHoldCommand(previous, ControlSource::TerminalKeyboard);
    }

    void RequestQuit() {
        const std::string message = "[TerminalKeyboard] Esc：请求退出程序。";
        FRC_HIGHLIGHT(message); controller_->AppendUiLog(message);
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

class LogitechGamepadControl {
public:
    LogitechGamepadControl(
        MotionPublisherController* controller,
        std::string device_path,
        int deadzone)
        : controller_(controller),
          device_path_(std::move(device_path)),
          deadzone_(std::max(0, std::min(deadzone, 32767))) {}

    ~LogitechGamepadControl() { Stop(); }

    bool Start() {
        if (fd_ >= 0) return true;
        fd_ = open(device_path_.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
        if (fd_ < 0) {
            const std::string message = "[Gamepad] 无法打开 " + device_path_ + "：" + std::strerror(errno);
            FRC_ERROR(message); controller_->AppendUiLog(message); return false;
        }

        char name[128] = {};
        unsigned char axes = 0;
        unsigned char buttons = 0;
        if (ioctl(fd_, JSIOCGNAME(sizeof(name)), name) < 0) {
            std::strncpy(name, "unknown joystick", sizeof(name) - 1);
        }
        ioctl(fd_, JSIOCGAXES, &axes);
        ioctl(fd_, JSIOCGBUTTONS, &buttons);
        axes_.assign(std::max<int>(axes, 8), 0);

        {
            std::ostringstream stream;
            stream << "[Gamepad] 已启用：" << name << "；设备=" << device_path_
                   << "；轴=" << static_cast<int>(axes)
                   << "；按钮=" << static_cast<int>(buttons)
                   << "；deadzone=" << deadzone_;
            const std::string message = stream.str();
            FRC_SUCCESS(message); controller_->AppendUiLog(message);
        }
        {
            const std::string message = "[Gamepad] 左摇杆/方向键移动，右摇杆水平轴旋转；按钮 0-8 播放 motion1-9，按钮 9 全部停止。默认按 Logitech XInput 轴布局映射。";
            FRC_HIGHLIGHT(message); controller_->AppendUiLog(message);
        }
        return true;
    }

    void Poll() {
        if (fd_ >= 0) ReadEvents();
    }

    void Stop() {
        const bool was_open = fd_ >= 0;
        if (active_hold_ != MotionCommand::None && controller_) {
            controller_->StopHoldCommand(active_hold_, ControlSource::LogitechGamepad);
            active_hold_ = MotionCommand::None;
        }
        if (fd_ >= 0) { close(fd_); fd_ = -1; }
        if (was_open && controller_) {
            const std::string message = "[Gamepad] 罗技手柄控制已关闭。";
            FRC_INFO(message); controller_->AppendUiLog(message);
        }
    }

private:
    int AxisValue(int index) const {
        return index >= 0 && static_cast<std::size_t>(index) < axes_.size()
            ? axes_[static_cast<std::size_t>(index)] : 0;
    }

    MotionCommand AxisCommand() const {
        int move_x = AxisValue(0);
        int move_y = AxisValue(1);
        const int dpad_x = AxisValue(6);
        const int dpad_y = AxisValue(7);
        const int rotate_x = AxisValue(3);
        if (std::abs(dpad_x) > deadzone_) move_x = dpad_x;
        if (std::abs(dpad_y) > deadzone_) move_y = dpad_y;

        const int ax = std::abs(move_x);
        const int ay = std::abs(move_y);
        const int ar = std::abs(rotate_x);
        const int maximum = std::max(ax, std::max(ay, ar));
        if (maximum <= deadzone_) return MotionCommand::None;
        if (maximum == ar) return rotate_x < 0 ? MotionCommand::LeftRotate : MotionCommand::RightRotate;
        if (maximum == ay) return move_y < 0 ? MotionCommand::Forward : MotionCommand::Backward;
        return move_x < 0 ? MotionCommand::Left : MotionCommand::Right;
    }

    void UpdateHoldCommand() {
        const MotionCommand next = AxisCommand();
        if (next == active_hold_) return;
        if (active_hold_ != MotionCommand::None) {
            controller_->StopHoldCommand(active_hold_, ControlSource::LogitechGamepad);
        }
        active_hold_ = next;
        if (active_hold_ != MotionCommand::None) {
            controller_->StartHoldCommand(active_hold_, ControlSource::LogitechGamepad);
        }
    }

    void ReadEvents() {
        if (fd_ < 0) return;
        js_event event{};
        while (true) {
            const ssize_t bytes = read(fd_, &event, sizeof(event));
            if (bytes == static_cast<ssize_t>(sizeof(event))) {
                const unsigned char type = event.type & static_cast<unsigned char>(~JS_EVENT_INIT);
                if (type == JS_EVENT_AXIS) {
                    if (event.number >= axes_.size()) axes_.resize(event.number + 1, 0);
                    axes_[event.number] = event.value;
                    UpdateHoldCommand();
                } else if (type == JS_EVENT_BUTTON && event.value != 0) {
                    HandleButton(event.number);
                }
                continue;
            }
            if (bytes < 0 && errno == EINTR) continue;
            if (bytes < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return;
            const std::string message = "[Gamepad] 手柄断开或读取失败；手柄控制已自动禁用，其他控制方式继续运行。";
            FRC_WARN(message); controller_->AppendUiLog(message);
            if (controller_->ActiveControlSource() == ControlSource::LogitechGamepad) {
                controller_->StopAll(ControlSource::LogitechGamepad);
            }
            Stop();
            return;
        }
    }

    void HandleButton(unsigned char button) {
        if (button <= 8) {
            if (AxisCommand() != MotionCommand::None) {
                const std::string message = "[Gamepad] 请先松开摇杆，再播放一次性 motion。";
                FRC_WARN(message); controller_->AppendUiLog(message); return;
            }
            controller_->PlayMotion(static_cast<std::size_t>(button), ControlSource::LogitechGamepad);
            return;
        }
        if (button == 9) controller_->StopAll(ControlSource::LogitechGamepad);
    }

    MotionPublisherController* controller_ = nullptr;
    std::string device_path_;
    int deadzone_ = 12000;
    int fd_ = -1;
    std::vector<int> axes_;
    MotionCommand active_hold_ = MotionCommand::None;
};


#if USE_QT
class MotionWebServer : public QObject {
public:
    explicit MotionWebServer(
        MotionPublisherController* controller,
        QObject* parent = nullptr)
        : QObject(parent), controller_(controller) {
        QObject::connect(
            &server_, &QTcpServer::newConnection,
            this, [this]() { AcceptPendingConnections(); });

        watchdog_timer_.setInterval(100);
        QObject::connect(
            &watchdog_timer_, &QTimer::timeout,
            this, [this]() { CheckRemoteHoldWatchdog(); });
    }

    void SetToken(QString token) { token_ = std::move(token); }

    bool Start(const QHostAddress& address, quint16 port) {
        if (server_.isListening()) return true;
        if (!server_.listen(address, port)) {
            { const QString log_message = QString("Web 控制服务启动失败：%1")
                    .arg(server_.errorString()); FRC_ERROR(log_message.toStdString()); controller_->AppendUiLog(log_message); };
            return false;
        }

        watchdog_timer_.start();
        { const QString log_message = QString("Web 控制服务已启动，监听 %1:%2")
                .arg(server_.serverAddress().toString())
                .arg(server_.serverPort()); FRC_SUCCESS(log_message.toStdString()); controller_->AppendUiLog(log_message); };

        const QStringList urls = AccessibleUrls();
        for (const QString& url : urls) {
            { const QString log_message = QString("[Web] 局域网控制地址：%1").arg(url); FRC_HIGHLIGHT(log_message.toStdString()); controller_->AppendUiLog(log_message); };
        }
        if (token_.isEmpty()) {
            { const QString log_message = "[Web] 访问令牌为空，局域网内任何设备都可以控制程序。"; FRC_WARN(log_message.toStdString()); controller_->AppendUiLog(log_message); };
        } else {
            { const QString log_message = "[Web] API 已启用访问令牌，请在网页中输入 --web-token 设置的值。"; FRC_SUCCESS(log_message.toStdString()); controller_->AppendUiLog(log_message); };
        }
        return true;
    }

    void Stop() {
        const bool was_listening = server_.isListening();
        watchdog_timer_.stop();
        StopRemoteHold();
        for (QTcpSocket* socket : buffers_.keys()) if (socket) socket->disconnectFromHost();
        buffers_.clear();
        server_.close();
        if (was_listening && controller_) { const QString log_message = "[Web] Web 控制服务已停止。"; FRC_INFO(log_message.toStdString()); controller_->AppendUiLog(log_message); };
    }

    quint16 Port() const { return server_.serverPort(); }

    QStringList AccessibleUrls() const {
        QStringList urls;
        const quint16 port = server_.serverPort();
        const QHostAddress listening = server_.serverAddress();

        if (listening == QHostAddress::LocalHost ||
            listening == QHostAddress::LocalHostIPv6) {
            urls << QString("http://127.0.0.1:%1/").arg(port);
            return urls;
        }

        const QList<QHostAddress> addresses = QNetworkInterface::allAddresses();
        for (const QHostAddress& address : addresses) {
            if (address.protocol() != QAbstractSocket::IPv4Protocol ||
                address.isLoopback()) {
                continue;
            }
            const QString url = QString("http://%1:%2/")
                .arg(address.toString())
                .arg(port);
            if (!urls.contains(url)) urls << url;
        }

        if (urls.isEmpty()) {
            urls << QString("http://127.0.0.1:%1/").arg(port);
        }
        return urls;
    }

private:
    static constexpr qint64 kRemoteHoldTimeoutMs = 1200;
    static constexpr int kMaximumRequestBytes = 64 * 1024;

    void AcceptPendingConnections() {
        while (server_.hasPendingConnections()) {
            QTcpSocket* socket = server_.nextPendingConnection();
            if (!socket) continue;

            buffers_.insert(socket, QByteArray());
            QObject::connect(
                socket, &QTcpSocket::readyRead,
                this, [this, socket]() { ReadFromSocket(socket); });
            QObject::connect(
                socket, &QTcpSocket::disconnected,
                this, [this, socket]() {
                    buffers_.remove(socket);
                    socket->deleteLater();
                });
        }
    }

    void ReadFromSocket(QTcpSocket* socket) {
        if (!socket || !buffers_.contains(socket)) return;

        QByteArray& buffer = buffers_[socket];
        buffer.append(socket->readAll());
        if (buffer.size() > kMaximumRequestBytes) {
            SendText(socket, 413, "Payload Too Large", "request too large");
            return;
        }

        const int header_end = buffer.indexOf("\r\n\r\n");
        if (header_end < 0) return;

        int content_length = 0;
        const QList<QByteArray> header_lines =
            buffer.left(header_end).split('\n');
        for (const QByteArray& raw_line : header_lines) {
            const QByteArray line = raw_line.trimmed();
            const int separator = line.indexOf(':');
            if (separator <= 0) continue;
            const QByteArray name = line.left(separator).trimmed().toLower();
            if (name == "content-length") {
                bool ok = false;
                content_length = line.mid(separator + 1).trimmed().toInt(&ok);
                if (!ok || content_length < 0) content_length = 0;
            }
        }

        const int total_length = header_end + 4 + content_length;
        if (buffer.size() < total_length) return;

        const QByteArray request = buffer.left(total_length);
        buffers_.remove(socket);
        HandleRequest(socket, request);
    }

    void HandleRequest(QTcpSocket* socket, const QByteArray& request) {
        const int header_end = request.indexOf("\r\n\r\n");
        if (header_end < 0) {
            SendText(socket, 400, "Bad Request", "invalid HTTP request");
            return;
        }

        const QList<QByteArray> lines =
            request.left(header_end).split('\n');
        if (lines.isEmpty()) {
            SendText(socket, 400, "Bad Request", "missing request line");
            return;
        }

        const QList<QByteArray> request_parts =
            lines.front().trimmed().split(' ');
        if (request_parts.size() < 2) {
            SendText(socket, 400, "Bad Request", "invalid request line");
            return;
        }

        const QByteArray method = request_parts[0].toUpper();
        const QUrl request_url = QUrl::fromEncoded(request_parts[1]);
        const QString path = request_url.path();
        const QUrlQuery query(request_url);

        QHash<QByteArray, QByteArray> headers;
        for (int i = 1; i < lines.size(); ++i) {
            const QByteArray line = lines[i].trimmed();
            const int separator = line.indexOf(':');
            if (separator <= 0) continue;
            headers.insert(
                line.left(separator).trimmed().toLower(),
                line.mid(separator + 1).trimmed());
        }

        if (method == "GET" && path == "/") {
            SendHtml(socket, WebPageHtml());
            return;
        }
        if (method == "GET" && path == "/favicon.ico") {
            SendResponse(socket, 204, "No Content", "text/plain", QByteArray());
            return;
        }
        if (method == "GET" && path == "/api/ping") {
            QJsonObject ping;
            ping["ok"] = true;
            ping["tokenRequired"] = !token_.isEmpty();
            SendJson(socket, 200, "OK", ping);
            return;
        }

        if (!IsAuthorized(headers)) {
            { const QString log_message = QString("[Web] 拒绝未授权请求：peer=%1；path=%2").arg(socket ? socket->peerAddress().toString() : QStringLiteral("unknown")).arg(path); FRC_WARN(log_message.toStdString()); controller_->AppendUiLog(log_message); };
            QJsonObject error;
            error["ok"] = false;
            error["error"] = "unauthorized";
            error["message"] = "访问令牌错误或缺失";
            SendJson(socket, 401, "Unauthorized", error);
            return;
        }

        if (method == "GET" && path == "/api/status") {
            SendJson(socket, 200, "OK", BuildStatusJson());
            return;
        }

        if (method != "POST") {
            SendText(socket, 405, "Method Not Allowed", "POST required");
            return;
        }

        if (path == "/api/hold/start") {
            const MotionCommand command = ParseHoldCommand(
                query.queryItemValue("command"));
            if (command == MotionCommand::None) {
                SendApiError(socket, 400, "无效的持续动作命令");
                return;
            }

            controller_->StartHoldCommand(command, ControlSource::Web);
            if (controller_->ActiveCommand() != command) {
                SendApiError(socket, 409, "当前动作无法被该持续命令接管");
                return;
            }

            remote_hold_command_ = command;
            last_remote_heartbeat_ms_ =
                QDateTime::currentMSecsSinceEpoch();
            SendJson(socket, 200, "OK", BuildStatusJson());
            return;
        }

        if (path == "/api/heartbeat") {
            const MotionCommand command = ParseHoldCommand(
                query.queryItemValue("command"));
            if (command != MotionCommand::None &&
                command == remote_hold_command_ &&
                controller_->ActiveCommand() == command) {
                last_remote_heartbeat_ms_ =
                    QDateTime::currentMSecsSinceEpoch();
            }
            SendJson(socket, 200, "OK", BuildStatusJson());
            return;
        }

        if (path == "/api/hold/stop") {
            const MotionCommand command = ParseHoldCommand(
                query.queryItemValue("command"));
            if (command != MotionCommand::None) {
                controller_->StopHoldCommand(command, ControlSource::Web);
            }
            if (remote_hold_command_ == command) {
                remote_hold_command_ = MotionCommand::None;
            }
            SendJson(socket, 200, "OK", BuildStatusJson());
            return;
        }

        if (path == "/api/motion") {
            bool ok = false;
            const int index = query.queryItemValue("index").toInt(&ok);
            if (!ok || index < 0 ||
                static_cast<std::size_t>(index) >= controller_->MotionCount()) {
                SendApiError(socket, 400, "motion 索引无效");
                return;
            }
            StopRemoteHold();
            controller_->PlayMotion(static_cast<std::size_t>(index), ControlSource::Web);
            SendJson(socket, 200, "OK", BuildStatusJson());
            return;
        }

        if (path == "/api/stop") {
            StopRemoteHold();
            controller_->StopAll(ControlSource::Web);
            SendJson(socket, 200, "OK", BuildStatusJson());
            return;
        }

        if (path == "/api/reload") {
            StopRemoteHold();
            controller_->ReloadMotions(ControlSource::Web);
            SendJson(socket, 200, "OK", BuildStatusJson());
            return;
        }

        SendText(socket, 404, "Not Found", "not found");
    }

    bool IsAuthorized(
        const QHash<QByteArray, QByteArray>& headers) const {
        if (token_.isEmpty()) return true;
        const QByteArray supplied = headers.value("x-motion-token");
        return !supplied.isEmpty() &&
               QString::fromUtf8(supplied) == token_;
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

    static MotionCommand ParseHoldCommand(const QString& value) {
        if (value == "forward") return MotionCommand::Forward;
        if (value == "backward" || value == "back") {
            return MotionCommand::Backward;
        }
        if (value == "left") return MotionCommand::Left;
        if (value == "right") return MotionCommand::Right;
        if (value == "left_rotate" || value == "left_rotat") {
            return MotionCommand::LeftRotate;
        }
        if (value == "right_rotate" || value == "right_rotat") {
            return MotionCommand::RightRotate;
        }
        return MotionCommand::None;
    }

    QJsonObject BuildStatusJson() const {
        QJsonObject root;
        root["ok"] = true;
        root["robot"] = QString::fromStdString(controller_->RobotName());
        root["topic"] = QString::fromStdString(controller_->TopicName());
        root["poseKey"] = QString::fromStdString(controller_->PoseKey());
        root["active"] = controller_->ActiveClipName();
        root["activeCommand"] = WebCommandName(controller_->ActiveCommand());
        root["activeControlSource"] = ControlSourceName(controller_->ActiveControlSource());
        root["activeMotionIndex"] = controller_->ActiveMotionIndex();
        root["frameIndex"] = static_cast<double>(
            controller_->CurrentFrameIndex());
        root["frameCount"] = static_cast<double>(
            controller_->ActiveClipFrameCount());
        root["publishedFrames"] = controller_->TotalPublishedFrames();
        root["timestamp"] = controller_->Timestamp();

        const Vec3& position = controller_->PublishedRootXyz();
        QJsonObject root_pose;
        root_pose["x"] = position[0];
        root_pose["y"] = position[1];
        root_pose["z"] = position[2];
        root_pose["yaw"] = controller_->PublishedRootYaw();
        root["root"] = root_pose;

        const MocapUE_Msg& frame = controller_->PublishedFrame();
        QJsonArray pose_points;
        for (std::size_t joint = 0; joint < kPoseJointCount; ++joint) {
            const std::size_t xyz = joint * 3;
            const std::size_t wxyz = joint * 4;
            QJsonObject point;
            point["index"] = static_cast<int>(joint);
            point["x"] = frame.xyz[xyz];
            point["y"] = frame.xyz[xyz + 1];
            point["z"] = frame.xyz[xyz + 2];
            point["w"] = frame.wxyz[wxyz];
            point["qx"] = frame.wxyz[wxyz + 1];
            point["qy"] = frame.wxyz[wxyz + 2];
            point["qz"] = frame.wxyz[wxyz + 3];
            pose_points.append(point);
        }
        root["points"] = pose_points;

        QJsonArray motions;
        for (std::size_t i = 0; i < controller_->MotionCount(); ++i) {
            const MotionClip* clip = controller_->MotionAt(i);
            if (!clip) continue;
            QJsonObject item;
            item["index"] = static_cast<int>(i);
            item["key"] = static_cast<int>(i + 1);
            item["name"] = QString::fromStdString(clip->name);
            item["path"] = QString::fromStdString(clip->relative_path);
            item["fps"] = clip->fps;
            item["frames"] = static_cast<double>(clip->frames.size());
            motions.append(item);
        }
        root["motions"] = motions;
        root["remoteHold"] = WebCommandName(remote_hold_command_);
        root["tokenRequired"] = !token_.isEmpty();
        return root;
    }

    void CheckRemoteHoldWatchdog() {
        if (remote_hold_command_ == MotionCommand::None) return;

        if (controller_->ActiveCommand() != remote_hold_command_ ||
            controller_->ActiveControlSource() != ControlSource::Web) {
            remote_hold_command_ = MotionCommand::None;
            return;
        }

        const qint64 elapsed = QDateTime::currentMSecsSinceEpoch() -
            last_remote_heartbeat_ms_;
        if (elapsed <= kRemoteHoldTimeoutMs) return;

        const MotionCommand timed_out = remote_hold_command_;
        remote_hold_command_ = MotionCommand::None;
        controller_->StopHoldCommand(timed_out, ControlSource::Web);
        { const QString log_message = QString("[Web] 心跳超时，自动停止：%1")
                .arg(CommandName(timed_out)); FRC_WARN(log_message.toStdString()); controller_->AppendUiLog(log_message); };
    }

    void StopRemoteHold() {
        if (remote_hold_command_ != MotionCommand::None) {
            const MotionCommand command = remote_hold_command_;
            remote_hold_command_ = MotionCommand::None;
            controller_->StopHoldCommand(command, ControlSource::Web);
        }
    }

    static QByteArray ReasonBody(const QString& text) {
        return text.toUtf8();
    }

    void SendApiError(QTcpSocket* socket, int status, const QString& message) {
        { const QString log_message = QString("[Web] API 请求被拒绝：status=%1；message=%2").arg(status).arg(message); FRC_WARN(log_message.toStdString()); controller_->AppendUiLog(log_message); };
        QJsonObject error;
        error["ok"] = false;
        error["message"] = message;
        SendJson(socket, status, status == 400 ? "Bad Request" : "Conflict", error);
    }

    void SendJson(
        QTcpSocket* socket,
        int status,
        const QByteArray& reason,
        const QJsonObject& object) {
        SendResponse(
            socket, status, reason,
            "application/json; charset=utf-8",
            QJsonDocument(object).toJson(QJsonDocument::Compact));
    }

    void SendHtml(QTcpSocket* socket, const QByteArray& html) {
        SendResponse(
            socket, 200, "OK",
            "text/html; charset=utf-8", html);
    }

    void SendText(
        QTcpSocket* socket,
        int status,
        const QByteArray& reason,
        const QString& body) {
        SendResponse(
            socket, status, reason,
            "text/plain; charset=utf-8", ReasonBody(body));
    }

    void SendResponse(
        QTcpSocket* socket,
        int status,
        const QByteArray& reason,
        const QByteArray& content_type,
        const QByteArray& body) {
        if (!socket) return;
        QByteArray response;
        response += "HTTP/1.1 " + QByteArray::number(status) + " " +
            reason + "\r\n";
        response += "Content-Type: " + content_type + "\r\n";
        response += "Content-Length: " + QByteArray::number(body.size()) +
            "\r\n";
        response += "Cache-Control: no-store\r\n";
        response += "X-Content-Type-Options: nosniff\r\n";
        response += "X-Frame-Options: DENY\r\n";
        response += "Content-Security-Policy: default-src 'self'; "
                    "script-src 'unsafe-inline'; style-src 'unsafe-inline'; "
                    "connect-src 'self'\r\n";
        response += "Connection: close\r\n\r\n";
        response += body;
        socket->write(response);
        socket->disconnectFromHost();
    }

    static QByteArray WebPageHtml() {
        return QByteArrayLiteral(R"HTML(
<!doctype html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
  <meta name="theme-color" content="#111827">
  <title>机器人 Motion 控制与 15 点姿态</title>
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
    <div><h1>机器人 Motion 控制与 15 点姿态</h1><div class="sub">每点 xyz + wxyz 四元数 · 拖动画面旋转 · 滚轮缩放</div></div>
    <div id="connection" class="badge">正在连接…</div>
  </header>

  <section class="panel">
    <div class="toolbar">
      <div class="field"><label for="token">访问令牌（与 --web-token 参数一致）</label><input id="token" type="password" autocomplete="current-password" placeholder="可留空"></div>
      <button id="applyToken" class="small-btn" type="button">应用令牌</button>
      <button id="reload" class="small-btn" type="button">重新扫描 Motion</button>
    </div>
    <div id="message" aria-live="polite"></div>
  </section>

  <section class="panel status-grid">
    <div class="stat"><small>机器人</small><strong id="robot">-</strong></div>
    <div class="stat"><small>Topic</small><strong id="topic">-</strong></div>
    <div class="stat"><small>当前动作</small><strong id="active">idle</strong></div>
    <div class="stat"><small>帧</small><strong id="frames">-</strong></div>
    <div class="stat"><small>Root X</small><strong id="rootX">-</strong></div>
    <div class="stat"><small>Root Y</small><strong id="rootY">-</strong></div>
    <div class="stat"><small>Root Z</small><strong id="rootZ">-</strong></div>
    <div class="stat"><small>Yaw</small><strong id="yaw">-</strong></div>
  </section>

  <section class="panel">
    <div class="viewer-head">
      <div><h2 class="section-title">实时 15 点姿态</h2><div class="sub">红点模式表示位置；姿态轴模式仅显示红、绿、蓝三个局部方向轴</div></div>
      <div class="viewer-tools"><span class="legend">按住鼠标拖动旋转 · 滚轮缩放</span><button id="poseMode" class="small-btn" type="button">切换到姿态轴</button></div>
    </div>
    <canvas id="poseCanvas"></canvas>
  </section>

  <div class="layout">
    <section class="panel">
      <h2 class="section-title" style="margin-bottom:12px">移动与旋转（按住按钮）</h2>
      <div class="pad">
        <button data-hold="left_rotate" type="button">↶<br>左转 Q</button>
        <button data-hold="forward" type="button">↑<br>前进 W</button>
        <button data-hold="right_rotate" type="button">↷<br>右转 E</button>
        <button data-hold="left" type="button">←<br>左移 A</button>
        <button id="stop" class="stop" type="button">■<br>全部停止</button>
        <button data-hold="right" type="button">→<br>右移 D</button>
        <div></div><button data-hold="backward" type="button">↓<br>后退 S</button><div></div>
      </div>
    </section>

    <section class="panel">
      <h2 class="section-title" style="margin-bottom:12px">一次性 Motion（数字键 1–9）</h2>
      <div id="motions" class="motions"><div class="sub">正在读取动作列表…</div></div>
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
  let zoom = 1.0;
  let drag = null;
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
    if(!posePoints.length) return {center:{x:0,y:0,z:0},radius:1,min:{x:-1,y:-1,z:-1},max:{x:1,y:1,z:1}};
    let min={x:Infinity,y:Infinity,z:Infinity}, max={x:-Infinity,y:-Infinity,z:-Infinity};
    posePoints.forEach(p=>{
      const x=Number(p.x)||0,y=Number(p.y)||0,z=Number(p.z)||0;
      min.x=Math.min(min.x,x);min.y=Math.min(min.y,y);min.z=Math.min(min.z,z);
      max.x=Math.max(max.x,x);max.y=Math.max(max.y,y);max.z=Math.max(max.z,z);
    });
    const center={x:(min.x+max.x)/2,y:(min.y+max.y)/2,z:(min.z+max.z)/2};
    const radius=Math.max(.05,Math.hypot(max.x-min.x,max.y-min.y,max.z-min.z)*.62);
    return {center,radius,min,max};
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
    const {center,radius,min,max}=info;
    const half=Math.max(radius*.95,Math.max(max.x-min.x,max.y-min.y)*.72,.15);
    const x0=center.x-half,x1=center.x+half,y0=center.y-half,y1=center.y+half;
    const floorZ=min.z-radius*.12,topZ=max.z+radius*.35;
    drawSurface([
      project({x:x0,y:y0,z:floorZ}),project({x:x1,y:y0,z:floorZ}),
      project({x:x1,y:y1,z:floorZ}),project({x:x0,y:y1,z:floorZ})
    ],'rgba(30,41,59,.38)','rgba(100,116,139,.34)');
    drawSurface([
      project({x:x0,y:y1,z:floorZ}),project({x:x1,y:y1,z:floorZ}),
      project({x:x1,y:y1,z:topZ}),project({x:x0,y:y1,z:topZ})
    ],'rgba(15,23,42,.30)','rgba(100,116,139,.30)');
    drawSurface([
      project({x:x0,y:y0,z:floorZ}),project({x:x0,y:y1,z:floorZ}),
      project({x:x0,y:y1,z:topZ}),project({x:x0,y:y0,z:topZ})
    ],'rgba(15,23,42,.24)','rgba(100,116,139,.26)');
    const divisions=12;
    for(let i=0;i<=divisions;++i){
      const t=i/divisions,x=x0+(x1-x0)*t,y=y0+(y1-y0)*t,z=floorZ+(topZ-floorZ)*t;
      drawLine(project({x,y:y0,z:floorZ}),project({x,y:y1,z:floorZ}),'rgba(100,116,139,.34)',1);
      drawLine(project({x:x0,y,z:floorZ}),project({x:x1,y,z:floorZ}),'rgba(100,116,139,.34)',1);
      drawLine(project({x,y:y1,z:floorZ}),project({x,y:y1,z:topZ}),'rgba(100,116,139,.28)',1);
      drawLine(project({x:x0,y:y1,z}),project({x:x1,y:y1,z}),'rgba(100,116,139,.28)',1);
      drawLine(project({x:x0,y,z:floorZ}),project({x:x0,y,z:topZ}),'rgba(100,116,139,.23)',1);
      drawLine(project({x:x0,y:y0,z}),project({x:x0,y:y1,z}),'rgba(100,116,139,.23)',1);
    }
  }
  function drawPose(){
    const rect=canvas.getBoundingClientRect(),w=rect.width,h=rect.height;
    if(w<=1||h<=1)return;
    ctx.clearRect(0,0,w,h);ctx.fillStyle='#080d18';ctx.fillRect(0,0,w,h);
    ctx.fillStyle='#94a3b8';ctx.font='13px system-ui';
    if(!posePoints.length){ctx.fillText('等待第一帧姿态数据…',18,28);return;}
    const info=sceneInfo(),{center,radius}=info,project=makeProject(w,h,center,radius);
    drawRoom(project,info);
    const axisLen=Math.max(radius*.16,.03);
    const origin=project(center);
    drawLine(origin,project({x:center.x+radius*.65,y:center.y,z:center.z}),'#7f1d1d',1);
    drawLine(origin,project({x:center.x,y:center.y+radius*.65,z:center.z}),'#166534',1);
    drawLine(origin,project({x:center.x,y:center.y,z:center.z+radius*.65}),'#1e40af',1);
    const ordered=posePoints.map((p,i)=>({p,i,screen:project({x:Number(p.x)||0,y:Number(p.y)||0,z:Number(p.z)||0})})).sort((a,b)=>a.screen.depth-b.screen.depth);
    ordered.forEach(item=>{
      const p=item.p,base={x:Number(p.x)||0,y:Number(p.y)||0,z:Number(p.z)||0},s=item.screen;
      if(poseMode===1){
        const axes=[
          {v:quatRotate(p,{x:axisLen,y:0,z:0}),c:'#ff5b5b'},
          {v:quatRotate(p,{x:0,y:axisLen,z:0}),c:'#51e37b'},
          {v:quatRotate(p,{x:0,y:0,z:axisLen}),c:'#5b9cff'}
        ];
        axes.forEach(a=>{const e=project({x:base.x+a.v.x,y:base.y+a.v.y,z:base.z+a.v.z});drawLine(s,e,a.c,2);});
      }
      if(poseMode===0){ctx.fillStyle='#ff3b3b';ctx.beginPath();ctx.arc(s.x,s.y,5,0,Math.PI*2);ctx.fill();}
    });
    ctx.fillStyle='#94a3b8';ctx.font='12px system-ui';ctx.fillText(poseMode===0?'模式：仅红点':'模式：仅局部姿态轴',14,h-14);
  }
  function setPoseMode(mode){
    poseMode=mode?1:0;
    $('poseMode').textContent=poseMode?'切换到仅红点':'切换到姿态轴';
    drawPose();
  }

  canvas.addEventListener('pointerdown',e=>{if(e.button!==0)return;e.preventDefault();drag={x:e.clientX,y:e.clientY,yaw:viewYaw,pitch:viewPitch};canvas.setPointerCapture?.(e.pointerId);});
  canvas.addEventListener('pointermove',e=>{if(!drag)return;viewYaw=drag.yaw+(e.clientX-drag.x)*.008;viewPitch=Math.max(-1.25,Math.min(1.25,drag.pitch+(e.clientY-drag.y)*.008));drawPose();});
  const endCanvasDrag=e=>{drag=null;if(e&&canvas.hasPointerCapture?.(e.pointerId))canvas.releasePointerCapture(e.pointerId);};
  canvas.addEventListener('pointerup',endCanvasDrag);canvas.addEventListener('pointercancel',endCanvasDrag);canvas.addEventListener('lostpointercapture',()=>{drag=null;});
  canvas.addEventListener('wheel',e=>{e.preventDefault();zoom=Math.max(.35,Math.min(4,zoom*Math.exp(-e.deltaY*.001)));drawPose();},{passive:false});
  $('poseMode').addEventListener('click',()=>setPoseMode(!poseMode));
  window.addEventListener('resize',resizeCanvas);

  function renderMotions(items, activeIndex){
    const box = $('motions');
    box.replaceChildren();
    if(!items || !items.length){ box.innerHTML='<div class="sub">没有加载到 motion*.json</div>'; return; }
    items.forEach(item => {
      const button = document.createElement('button');
      button.type='button'; button.className='motion';
      if(item.index === activeIndex) button.classList.add('active');
      button.textContent = `${item.key}  ${item.name}`;
      const detail = document.createElement('span');
      detail.textContent = `${item.frames} 帧 · ${Number(item.fps).toFixed(1)} FPS`;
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
    $('active').textContent=s.active || 'idle';
    $('frames').textContent=`${Number(s.frameIndex)+1} / ${s.frameCount} · 发布 ${s.publishedFrames}`;
    const r=s.root||{}; $('rootX').textContent=Number(r.x||0).toFixed(3); $('rootY').textContent=Number(r.y||0).toFixed(3);
    $('rootZ').textContent=Number(r.z||0).toFixed(3); $('yaw').textContent=Number(r.yaw||0).toFixed(3);
    posePoints=Array.isArray(s.points)?s.points:[];drawPose();
    document.querySelectorAll('[data-hold]').forEach(b => b.classList.toggle('active', b.dataset.hold===s.activeCommand));
    renderMotions(s.motions,s.activeMotionIndex);
    setConnection('已连接',true);
  }
  async function refresh(){
    if(polling) return; polling=true;
    try{ const s=await api('/api/status'); applyStatus(s); showMessage(''); }
    catch(error){
      setConnection(error.status===401?'需要令牌':'连接失败',false);
      showMessage(error.status===401?'请输入正确的访问令牌。':error.message,'error');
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
  $('reload').addEventListener('click',async()=>{ try{await api('/api/reload','POST');await refresh();showMessage('Motion 列表已重新扫描。','ok');}catch(e){showMessage(e.message,'error');} });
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
  window.addEventListener('pagehide',()=>{if(held)navigator.sendBeacon(`/api/hold/stop?command=${encodeURIComponent(held)}`);});

  setPoseMode(0);resizeCanvas();refresh();setInterval(refresh,100);
})();
</script>
</body>
</html>
)HTML");
    }

    MotionPublisherController* controller_ = nullptr;
    QTcpServer server_;
    QHash<QTcpSocket*, QByteArray> buffers_;
    QTimer watchdog_timer_;
    QString token_;
    MotionCommand remote_hold_command_ = MotionCommand::None;
    qint64 last_remote_heartbeat_ms_ = 0;
};


enum class PoseViewMode {
    PointsOnly,
    OrientationAxes
};

class PoseVisualizationWidget : public QWidget {
public:
    explicit PoseVisualizationWidget(QWidget* parent = nullptr)
        : QWidget(parent) {
        setMinimumHeight(720);
        setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
        setCursor(Qt::OpenHandCursor);
        setMouseTracking(true);
    }

    void SetFrame(const MocapUE_Msg& frame) {
        frame_ = frame;
        has_frame_ = true;
        update();
    }

    void SetViewMode(PoseViewMode mode) {
        mode_ = mode;
        update();
    }

    PoseViewMode ViewMode() const { return mode_; }

protected:
    void paintEvent(QPaintEvent*) override {
        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing, true);
        painter.fillRect(rect(), QColor(8, 13, 24));

        if (!has_frame_) {
            painter.setPen(QColor(148, 163, 184));
            painter.drawText(rect().adjusted(18, 18, -18, -18),
                             Qt::AlignLeft | Qt::AlignTop,
                             QStringLiteral("等待第一帧姿态数据…"));
            return;
        }

        V3 minimum{1.0e30, 1.0e30, 1.0e30};
        V3 maximum{-1.0e30, -1.0e30, -1.0e30};
        for (std::size_t joint = 0; joint < kPoseJointCount; ++joint) {
            const V3 p = Position(joint);
            minimum.x = std::min(minimum.x, p.x);
            minimum.y = std::min(minimum.y, p.y);
            minimum.z = std::min(minimum.z, p.z);
            maximum.x = std::max(maximum.x, p.x);
            maximum.y = std::max(maximum.y, p.y);
            maximum.z = std::max(maximum.z, p.z);
        }

        const V3 center{
            (minimum.x + maximum.x) * 0.5,
            (minimum.y + maximum.y) * 0.5,
            (minimum.z + maximum.z) * 0.5
        };
        const double dx = maximum.x - minimum.x;
        const double dy = maximum.y - minimum.y;
        const double dz = maximum.z - minimum.z;
        const double radius = std::max(0.05, std::sqrt(dx * dx + dy * dy + dz * dz) * 0.62);
        const double axis_length = std::max(0.03, radius * 0.16);

        const Projection projection{
            center,
            view_yaw_,
            view_pitch_,
            0.84 * static_cast<double>(std::min(width(), height())) /
                (2.0 * radius) * zoom_,
            width() * 0.5,
            height() * 0.5
        };

        DrawRoom(painter, projection, minimum, maximum, center, radius);

        const QPointF origin = Project(center, projection);
        DrawLine(painter, origin,
                 Project(V3{center.x + radius * 0.65, center.y, center.z}, projection),
                 QColor(127, 29, 29), 1.0);
        DrawLine(painter, origin,
                 Project(V3{center.x, center.y + radius * 0.65, center.z}, projection),
                 QColor(22, 101, 52), 1.0);
        DrawLine(painter, origin,
                 Project(V3{center.x, center.y, center.z + radius * 0.65}, projection),
                 QColor(30, 64, 175), 1.0);

        struct DrawJoint {
            std::size_t index = 0;
            double depth = 0.0;
        };
        std::array<DrawJoint, kPoseJointCount> ordered{};
        for (std::size_t joint = 0; joint < kPoseJointCount; ++joint) {
            ordered[joint] = {joint, Depth(Position(joint), projection)};
        }
        std::sort(ordered.begin(), ordered.end(),
                  [](const DrawJoint& lhs, const DrawJoint& rhs) {
                      return lhs.depth < rhs.depth;
                  });

        for (const DrawJoint& item : ordered) {
            const V3 position = Position(item.index);
            const QPointF point = Project(position, projection);

            if (mode_ == PoseViewMode::OrientationAxes) {
                const Quat q = Orientation(item.index);
                DrawPoseAxis(painter, projection, position, q,
                             V3{axis_length, 0.0, 0.0}, QColor(255, 91, 91));
                DrawPoseAxis(painter, projection, position, q,
                             V3{0.0, axis_length, 0.0}, QColor(81, 227, 123));
                DrawPoseAxis(painter, projection, position, q,
                             V3{0.0, 0.0, axis_length}, QColor(91, 156, 255));
            }

            if (mode_ == PoseViewMode::PointsOnly) {
                painter.setPen(Qt::NoPen);
                painter.setBrush(QColor(255, 59, 59));
                painter.drawEllipse(point, 5.0, 5.0);
            }
        }

        painter.setPen(QColor(148, 163, 184));
        painter.drawText(
            QRectF(14.0, height() - 28.0, width() - 28.0, 20.0),
            mode_ == PoseViewMode::PointsOnly
                ? QStringLiteral("模式：仅红点")
                : QStringLiteral("模式：仅局部姿态轴"));
    }

    void mousePressEvent(QMouseEvent* event) override {
        if (event && event->button() == Qt::LeftButton) {
            dragging_ = true;
            drag_start_ = event->pos();
            drag_start_yaw_ = view_yaw_;
            drag_start_pitch_ = view_pitch_;
            setCursor(Qt::ClosedHandCursor);
            event->accept();
            return;
        }
        QWidget::mousePressEvent(event);
    }

    void mouseMoveEvent(QMouseEvent* event) override {
        if (dragging_ && event) {
            const QPoint delta = event->pos() - drag_start_;
            view_yaw_ = drag_start_yaw_ + static_cast<double>(delta.x()) * 0.008;
            view_pitch_ = std::max(
                -1.25,
                std::min(1.25,
                         drag_start_pitch_ + static_cast<double>(delta.y()) * 0.008));
            update();
            event->accept();
            return;
        }
        QWidget::mouseMoveEvent(event);
    }

    void mouseReleaseEvent(QMouseEvent* event) override {
        if (event && event->button() == Qt::LeftButton && dragging_) {
            dragging_ = false;
            setCursor(Qt::OpenHandCursor);
            event->accept();
            return;
        }
        QWidget::mouseReleaseEvent(event);
    }

    void wheelEvent(QWheelEvent* event) override {
        if (!event) return;
        const int delta = event->angleDelta().y();
        if (delta != 0) {
            zoom_ *= std::exp(static_cast<double>(delta) * 0.0015);
            zoom_ = std::max(0.35, std::min(4.0, zoom_));
            update();
        }
        event->accept();
    }

private:
    struct V3 {
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
    };

    struct Projection {
        V3 center;
        double yaw = 0.0;
        double pitch = 0.0;
        double scale = 1.0;
        double screen_x = 0.0;
        double screen_y = 0.0;
    };

    V3 Position(std::size_t joint) const {
        const std::size_t xyz = joint * 3;
        return {
            frame_.xyz[xyz],
            frame_.xyz[xyz + 1],
            frame_.xyz[xyz + 2]
        };
    }

    Quat Orientation(std::size_t joint) const {
        const std::size_t wxyz = joint * 4;
        return NormalizeQuaternion({
            frame_.wxyz[wxyz],
            frame_.wxyz[wxyz + 1],
            frame_.wxyz[wxyz + 2],
            frame_.wxyz[wxyz + 3]
        });
    }

    static V3 RotateByQuaternion(const Quat& input, const V3& value) {
        const Quat q = NormalizeQuaternion(input);
        const V3 qv{q[1], q[2], q[3]};
        const V3 t{
            2.0 * (qv.y * value.z - qv.z * value.y),
            2.0 * (qv.z * value.x - qv.x * value.z),
            2.0 * (qv.x * value.y - qv.y * value.x)
        };
        return {
            value.x + q[0] * t.x + (qv.y * t.z - qv.z * t.y),
            value.y + q[0] * t.y + (qv.z * t.x - qv.x * t.z),
            value.z + q[0] * t.z + (qv.x * t.y - qv.y * t.x)
        };
    }

    static QPointF Project(const V3& point, const Projection& projection) {
        const double dx = point.x - projection.center.x;
        const double dy = point.y - projection.center.y;
        const double dz = point.z - projection.center.z;
        const double cosine_yaw = std::cos(projection.yaw);
        const double sine_yaw = std::sin(projection.yaw);
        const double cosine_pitch = std::cos(projection.pitch);
        const double sine_pitch = std::sin(projection.pitch);
        const double horizontal = cosine_yaw * dx - sine_yaw * dy;
        const double yawed_depth = sine_yaw * dx + cosine_yaw * dy;
        const double vertical =
            -sine_pitch * yawed_depth + cosine_pitch * dz;
        return {
            projection.screen_x + horizontal * projection.scale,
            projection.screen_y - vertical * projection.scale
        };
    }

    static double Depth(const V3& point, const Projection& projection) {
        const double dx = point.x - projection.center.x;
        const double dy = point.y - projection.center.y;
        const double dz = point.z - projection.center.z;
        const double yawed_depth =
            std::sin(projection.yaw) * dx + std::cos(projection.yaw) * dy;
        return std::cos(projection.pitch) * yawed_depth +
               std::sin(projection.pitch) * dz;
    }

    static void DrawLine(
        QPainter& painter,
        const QPointF& begin,
        const QPointF& end,
        const QColor& color,
        double width) {
        painter.setPen(QPen(color, width, Qt::SolidLine, Qt::RoundCap));
        painter.drawLine(begin, end);
    }

    static void DrawSurface(
        QPainter& painter,
        const Projection& projection,
        const std::array<V3, 4>& corners,
        const QColor& fill,
        const QColor& outline) {
        QPolygonF polygon;
        for (const V3& corner : corners) polygon << Project(corner, projection);
        painter.setPen(QPen(outline, 1.0));
        painter.setBrush(fill);
        painter.drawPolygon(polygon);
    }

    static void DrawRoom(
        QPainter& painter,
        const Projection& projection,
        const V3& minimum,
        const V3& maximum,
        const V3& center,
        double radius) {
        const double half = std::max(
            std::max(radius * 0.95,
                     std::max(maximum.x - minimum.x,
                              maximum.y - minimum.y) * 0.72),
            0.15);
        const double x0 = center.x - half;
        const double x1 = center.x + half;
        const double y0 = center.y - half;
        const double y1 = center.y + half;
        const double floor_z = minimum.z - radius * 0.12;
        const double top_z = maximum.z + radius * 0.35;

        DrawSurface(
            painter, projection,
            {{{x0, y0, floor_z}, {x1, y0, floor_z},
              {x1, y1, floor_z}, {x0, y1, floor_z}}},
            QColor(30, 41, 59, 96), QColor(100, 116, 139, 90));
        DrawSurface(
            painter, projection,
            {{{x0, y1, floor_z}, {x1, y1, floor_z},
              {x1, y1, top_z}, {x0, y1, top_z}}},
            QColor(15, 23, 42, 76), QColor(100, 116, 139, 76));
        DrawSurface(
            painter, projection,
            {{{x0, y0, floor_z}, {x0, y1, floor_z},
              {x0, y1, top_z}, {x0, y0, top_z}}},
            QColor(15, 23, 42, 62), QColor(100, 116, 139, 66));

        constexpr int kDivisions = 12;
        for (int i = 0; i <= kDivisions; ++i) {
            const double t = static_cast<double>(i) / kDivisions;
            const double x = x0 + (x1 - x0) * t;
            const double y = y0 + (y1 - y0) * t;
            const double z = floor_z + (top_z - floor_z) * t;

            DrawLine(painter, Project({x, y0, floor_z}, projection),
                     Project({x, y1, floor_z}, projection),
                     QColor(100, 116, 139, 88), 1.0);
            DrawLine(painter, Project({x0, y, floor_z}, projection),
                     Project({x1, y, floor_z}, projection),
                     QColor(100, 116, 139, 88), 1.0);

            DrawLine(painter, Project({x, y1, floor_z}, projection),
                     Project({x, y1, top_z}, projection),
                     QColor(100, 116, 139, 72), 1.0);
            DrawLine(painter, Project({x0, y1, z}, projection),
                     Project({x1, y1, z}, projection),
                     QColor(100, 116, 139, 72), 1.0);

            DrawLine(painter, Project({x0, y, floor_z}, projection),
                     Project({x0, y, top_z}, projection),
                     QColor(100, 116, 139, 58), 1.0);
            DrawLine(painter, Project({x0, y0, z}, projection),
                     Project({x0, y1, z}, projection),
                     QColor(100, 116, 139, 58), 1.0);
        }
    }

    static void DrawPoseAxis(
        QPainter& painter,
        const Projection& projection,
        const V3& origin,
        const Quat& orientation,
        const V3& local_axis,
        const QColor& color) {
        const V3 rotated = RotateByQuaternion(orientation, local_axis);
        const V3 endpoint{
            origin.x + rotated.x,
            origin.y + rotated.y,
            origin.z + rotated.z
        };
        const QPointF begin = Project(origin, projection);
        const QPointF end = Project(endpoint, projection);
        DrawLine(painter, begin, end, color, 2.0);
    }

    MocapUE_Msg frame_{};
    bool has_frame_ = false;
    PoseViewMode mode_ = PoseViewMode::PointsOnly;
    double view_yaw_ = -0.72;
    double view_pitch_ = 0.48;
    double zoom_ = 1.0;
    bool dragging_ = false;
    QPoint drag_start_;
    double drag_start_yaw_ = 0.0;
    double drag_start_pitch_ = 0.0;
};

class MotionControlWindow : public QMainWindow {
public:
    explicit MotionControlWindow(
        MotionPublisherController* controller,
        QWidget* parent = nullptr)
        : QMainWindow(parent), controller_(controller) {
        setWindowTitle("Motion 可视化控制台");
        resize(1180, 1420);
        setMinimumSize(900, 980);
        BuildUi();
        ApplyStyle();

        qApp->installEventFilter(this);

        controller_->SetLogCallback(
            [this](const QString& message) { AppendLog(message); });
        controller_->SetStatusCallback(
            [this]() { RefreshStatus(); });
        controller_->SetMotionsChangedCallback(
            [this]() { RebuildMotionButtons(); });

        RefreshStatus();
        RebuildMotionButtons();
    }

    ~MotionControlWindow() override {
        qApp->removeEventFilter(this);
    }

protected:
    bool eventFilter(QObject* watched, QEvent* event) override {
        (void)watched;

        if (watched == this && event->type() == QEvent::WindowDeactivate) {
            if (controller_->ActiveControlSource() == ControlSource::QtWindow) {
                controller_->StopAll(ControlSource::QtWindow);
            }
            return QMainWindow::eventFilter(watched, event);
        }

        if (event->type() != QEvent::KeyPress &&
            event->type() != QEvent::KeyRelease) {
            return QMainWindow::eventFilter(watched, event);
        }

        auto* key_event = static_cast<QKeyEvent*>(event);
        const bool pressed = event->type() == QEvent::KeyPress;
        if (key_event->isAutoRepeat()) return IsHandledKey(key_event->key());

        const MotionCommand command = CommandFromQtKey(key_event->key());
        if (command != MotionCommand::None) {
            if (pressed) controller_->StartHoldCommand(command, ControlSource::QtWindow);
            else controller_->StopHoldCommand(command, ControlSource::QtWindow);
            return true;
        }

        if (pressed && key_event->key() >= Qt::Key_1 &&
            key_event->key() <= Qt::Key_9) {
            const std::size_t index = static_cast<std::size_t>(
                key_event->key() - Qt::Key_1);
            controller_->PlayMotion(index, ControlSource::QtWindow);
            return true;
        }

        if (pressed && key_event->key() == Qt::Key_0) {
            controller_->StopActiveMotion(ControlSource::QtWindow);
            return true;
        }

        if (pressed && key_event->key() == Qt::Key_Escape) {
            close();
            return true;
        }

        return QMainWindow::eventFilter(watched, event);
    }

    void closeEvent(QCloseEvent* event) override {
        if (controller_->ActiveControlSource() == ControlSource::QtWindow) {
            controller_->StopAll(ControlSource::QtWindow);
        }
        { const QString log_message = "[QtWindow] 本地 Qt 控制窗口已关闭；其他控制方式继续运行。"; FRC_INFO(log_message.toStdString()); controller_->AppendUiLog(log_message); };
        event->accept();
    }

private:
    static MotionCommand CommandFromQtKey(int key) {
        switch (key) {
            case Qt::Key_W:
            case Qt::Key_Up: return MotionCommand::Forward;
            case Qt::Key_S:
            case Qt::Key_Down: return MotionCommand::Backward;
            case Qt::Key_A:
            case Qt::Key_Left: return MotionCommand::Left;
            case Qt::Key_D:
            case Qt::Key_Right: return MotionCommand::Right;
            case Qt::Key_Q: return MotionCommand::LeftRotate;
            case Qt::Key_E: return MotionCommand::RightRotate;
            default: return MotionCommand::None;
        }
    }

    static bool IsHandledKey(int key) {
        return CommandFromQtKey(key) != MotionCommand::None ||
               (key >= Qt::Key_0 && key <= Qt::Key_9) ||
               key == Qt::Key_Escape;
    }

    void BuildUi() {
        auto* central = new QWidget(this);
        auto* root_layout = new QVBoxLayout(central);
        root_layout->setContentsMargins(18, 18, 18, 18);
        root_layout->setSpacing(14);

        auto* title_row = new QHBoxLayout();
        auto* title = new QLabel("机器人 Motion 控制", central);
        title->setObjectName("pageTitle");
        auto* subtitle = new QLabel(
            "鼠标操作或使用 W/A/S/D、方向键、Q/E、数字键 1-9",
            central);
        subtitle->setObjectName("subtitle");
        title_row->addWidget(title);
        title_row->addStretch();
        title_row->addWidget(subtitle);
        root_layout->addLayout(title_row);

        auto* status_group = new QGroupBox("运行状态", central);
        auto* status_grid = new QGridLayout(status_group);
        status_grid->setHorizontalSpacing(18);
        status_grid->setVerticalSpacing(10);

        robot_value_ = CreateValueLabel();
        topic_value_ = CreateValueLabel();
        pose_value_ = CreateValueLabel();
        active_value_ = CreateValueLabel();
        frame_value_ = CreateValueLabel();
        root_value_ = CreateValueLabel();

        AddStatusRow(status_grid, 0, 0, "机器人", robot_value_);
        AddStatusRow(status_grid, 0, 2, "Topic", topic_value_);
        AddStatusRow(status_grid, 1, 0, "Pose key", pose_value_);
        AddStatusRow(status_grid, 1, 2, "当前动作", active_value_);
        AddStatusRow(status_grid, 2, 0, "帧状态", frame_value_);
        AddStatusRow(status_grid, 2, 2, "Root", root_value_);
        status_grid->setColumnStretch(1, 1);
        status_grid->setColumnStretch(3, 2);
        root_layout->addWidget(status_group);

        auto* pose_group = new QGroupBox("实时 15 点姿态", central);
        auto* pose_layout = new QVBoxLayout(pose_group);
        auto* pose_toolbar = new QHBoxLayout();
        auto* pose_hint = new QLabel(
            "红点模式表示位置；姿态轴模式仅显示红、绿、蓝三个局部方向轴。按住鼠标拖动旋转，滚轮缩放。",
            pose_group);
        pose_hint->setObjectName("subtitle");
        pose_mode_button_ = new QPushButton("切换到姿态轴", pose_group);
        pose_mode_button_->setObjectName("secondaryButton");
        QObject::connect(pose_mode_button_, &QPushButton::clicked,
                         this, [this]() { TogglePoseViewMode(); });
        pose_toolbar->addWidget(pose_hint);
        pose_toolbar->addStretch();
        pose_toolbar->addWidget(pose_mode_button_);
        pose_layout->addLayout(pose_toolbar);
        pose_view_ = new PoseVisualizationWidget(pose_group);
        pose_layout->addWidget(pose_view_);
        root_layout->addWidget(pose_group, 2);

        auto* control_row = new QHBoxLayout();
        control_row->setSpacing(14);

        auto* movement_group = new QGroupBox("移动与旋转（按住播放）", central);
        auto* movement_grid = new QGridLayout(movement_group);
        movement_grid->setSpacing(10);

        AddHoldButton(movement_grid, 0, 0, "↶\n左转 Q", MotionCommand::LeftRotate);
        AddHoldButton(movement_grid, 0, 1, "↑\n前进 W", MotionCommand::Forward);
        AddHoldButton(movement_grid, 0, 2, "↷\n右转 E", MotionCommand::RightRotate);
        AddHoldButton(movement_grid, 1, 0, "←\n左移 A", MotionCommand::Left);

        auto* stop_button = new QPushButton("■\n全部停止", movement_group);
        stop_button->setObjectName("stopButton");
        stop_button->setMinimumSize(120, 76);
        QObject::connect(stop_button, &QPushButton::clicked,
                         this, [this]() { controller_->StopAll(ControlSource::QtWindow); });
        movement_grid->addWidget(stop_button, 1, 1);

        AddHoldButton(movement_grid, 1, 2, "→\n右移 D", MotionCommand::Right);
        AddHoldButton(movement_grid, 2, 1, "↓\n后退 S", MotionCommand::Backward);
        control_row->addWidget(movement_group, 1);

        auto* motion_group = new QGroupBox("一次性 Motion", central);
        auto* motion_outer = new QVBoxLayout(motion_group);

        auto* motion_toolbar = new QHBoxLayout();
        motion_count_label_ = new QLabel(motion_group);
        auto* reload_button = new QPushButton("重新扫描", motion_group);
        reload_button->setObjectName("secondaryButton");
        QObject::connect(reload_button, &QPushButton::clicked,
                         this, [this]() { controller_->ReloadMotions(ControlSource::QtWindow); });
        motion_toolbar->addWidget(motion_count_label_);
        motion_toolbar->addStretch();
        motion_toolbar->addWidget(reload_button);
        motion_outer->addLayout(motion_toolbar);

        motion_scroll_ = new QScrollArea(motion_group);
        motion_scroll_->setWidgetResizable(true);
        motion_scroll_->setFrameShape(QFrame::NoFrame);
        motion_container_ = new QWidget(motion_scroll_);
        motion_grid_ = new QGridLayout(motion_container_);
        motion_grid_->setSpacing(8);
        motion_grid_->setAlignment(Qt::AlignTop);
        motion_scroll_->setWidget(motion_container_);
        motion_outer->addWidget(motion_scroll_);
        control_row->addWidget(motion_group, 1);

        root_layout->addLayout(control_row, 1);

        auto* log_group = new QGroupBox("运行日志", central);
        auto* log_layout = new QVBoxLayout(log_group);
        log_view_ = new QTextEdit(log_group);
        log_view_->setReadOnly(true);
        log_view_->document()->setMaximumBlockCount(500);
        log_layout->addWidget(log_view_);
        root_layout->addWidget(log_group, 1);

        setCentralWidget(central);
        statusBar()->showMessage(
            "数字键 1-9 播放 motion；0 停止一次性 motion；Esc 退出");
    }

    void ApplyStyle() {
        setStyleSheet(R"(
            QMainWindow, QWidget {
                background: #f4f6f8;
                color: #1f2937;
                font-size: 14px;
            }
            QLabel#pageTitle {
                font-size: 24px;
                font-weight: 700;
                color: #111827;
            }
            QLabel#subtitle {
                color: #6b7280;
            }
            QGroupBox {
                background: #ffffff;
                border: 1px solid #d8dee8;
                border-radius: 10px;
                margin-top: 12px;
                padding-top: 12px;
                font-weight: 600;
            }
            QGroupBox::title {
                subcontrol-origin: margin;
                left: 14px;
                padding: 0 6px;
            }
            QLabel#fieldName {
                color: #6b7280;
            }
            QLabel#fieldValue {
                color: #111827;
                font-weight: 600;
            }
            QPushButton {
                background: #eef2f7;
                border: 1px solid #cbd5e1;
                border-radius: 9px;
                padding: 9px 12px;
                font-weight: 600;
            }
            QPushButton:hover {
                background: #e2e8f0;
            }
            QPushButton:pressed,
            QPushButton[active="true"] {
                background: #2563eb;
                color: white;
                border-color: #1d4ed8;
            }
            QPushButton#stopButton {
                background: #fee2e2;
                color: #991b1b;
                border-color: #fecaca;
            }
            QPushButton#stopButton:pressed {
                background: #dc2626;
                color: white;
            }
            QPushButton#secondaryButton {
                padding: 6px 12px;
            }
            QTextEdit {
                background: #111827;
                color: #d1fae5;
                border: 1px solid #374151;
                border-radius: 8px;
                font-family: monospace;
                selection-background-color: #2563eb;
            }
            QScrollArea {
                background: transparent;
            }
        )");
    }

    QLabel* CreateValueLabel() {
        auto* label = new QLabel("-", this);
        label->setObjectName("fieldValue");
        label->setTextInteractionFlags(Qt::TextSelectableByMouse);
        return label;
    }

    static void AddStatusRow(
        QGridLayout* grid, int row, int column,
        const QString& name, QLabel* value) {
        auto* name_label = new QLabel(name);
        name_label->setObjectName("fieldName");
        grid->addWidget(name_label, row, column);
        grid->addWidget(value, row, column + 1);
    }

    void AddHoldButton(
        QGridLayout* layout, int row, int column,
        const QString& text, MotionCommand command) {
        auto* button = new QPushButton(text, layout->parentWidget());
        button->setMinimumSize(120, 76);
        button->setProperty("active", false);
        QObject::connect(button, &QPushButton::pressed,
                         this, [this, command]() {
                             controller_->StartHoldCommand(command, ControlSource::QtWindow);
                         });
        QObject::connect(button, &QPushButton::released,
                         this, [this, command]() {
                             controller_->StopHoldCommand(command, ControlSource::QtWindow);
                         });
        layout->addWidget(button, row, column);
        hold_buttons_.push_back({command, button});
    }

    void TogglePoseViewMode() {
        pose_view_mode_ = pose_view_mode_ == PoseViewMode::PointsOnly
            ? PoseViewMode::OrientationAxes
            : PoseViewMode::PointsOnly;
        if (pose_view_) pose_view_->SetViewMode(pose_view_mode_);
        if (pose_mode_button_) {
            pose_mode_button_->setText(
                pose_view_mode_ == PoseViewMode::PointsOnly
                    ? QStringLiteral("切换到姿态轴")
                    : QStringLiteral("切换到仅红点"));
        }
    }

    void RebuildMotionButtons() {
        while (QLayoutItem* item = motion_grid_->takeAt(0)) {
            if (QWidget* widget = item->widget()) widget->deleteLater();
            delete item;
        }
        motion_buttons_.clear();

        const std::size_t count = controller_->MotionCount();
        motion_count_label_->setText(
            QString("已加载 %1 / %2").arg(static_cast<qulonglong>(count))
                .arg(static_cast<qulonglong>(kMaxMotionKeys)));

        if (count == 0) {
            auto* empty = new QLabel(
                "resources/data/ 中没有可用的 motion*.json",
                motion_container_);
            empty->setWordWrap(true);
            empty->setObjectName("subtitle");
            motion_grid_->addWidget(empty, 0, 0, 1, 2);
            return;
        }

        for (std::size_t i = 0; i < count; ++i) {
            const MotionClip* clip = controller_->MotionAt(i);
            if (!clip) continue;

            const QString text = QString("%1  %2\n%3 帧 · %4 FPS")
                .arg(static_cast<qulonglong>(i + 1))
                .arg(QString::fromStdString(clip->name))
                .arg(static_cast<qulonglong>(clip->frames.size()))
                .arg(clip->fps, 0, 'f', 1);
            auto* button = new QPushButton(text, motion_container_);
            button->setMinimumHeight(66);
            button->setProperty("active", false);
            button->setToolTip(QString::fromStdString(clip->relative_path));
            QObject::connect(button, &QPushButton::clicked,
                             this, [this, i]() {
                                 controller_->PlayMotion(i, ControlSource::QtWindow);
                             });
            motion_grid_->addWidget(
                button, static_cast<int>(i / 2), static_cast<int>(i % 2));
            motion_buttons_.push_back(button);
        }
    }

    void RefreshStatus() {
        robot_value_->setText(QString::fromStdString(controller_->RobotName()));
        topic_value_->setText(QString::fromStdString(controller_->TopicName()));
        pose_value_->setText(QString::fromStdString(controller_->PoseKey()));
        active_value_->setText(controller_->ActiveClipName());

        const std::size_t total = controller_->ActiveClipFrameCount();
        const std::size_t current = controller_->CurrentFrameIndex();
        frame_value_->setText(
            QString("%1 / %2 · 已发布 %3")
                .arg(static_cast<qulonglong>(
                    total == 0 ? 0 : std::min(current + 1, total)))
                .arg(static_cast<qulonglong>(total))
                .arg(controller_->TotalPublishedFrames()));

        const Vec3& root = controller_->PublishedRootXyz();
        root_value_->setText(
            QString("X %1  Y %2  Z %3  Yaw %4")
                .arg(root[0], 0, 'f', 3)
                .arg(root[1], 0, 'f', 3)
                .arg(root[2], 0, 'f', 3)
                .arg(controller_->PublishedRootYaw(), 0, 'f', 3));

        if (pose_view_) {
            pose_view_->SetFrame(controller_->PublishedFrame());
        }

        const MotionCommand active_command = controller_->ActiveCommand();
        for (auto& pair : hold_buttons_) {
            SetButtonActive(pair.second, pair.first == active_command);
        }
        for (std::size_t i = 0; i < motion_buttons_.size(); ++i) {
            const bool active = active_command == MotionCommand::Motion &&
                controller_->ActiveMotionIndex() == static_cast<int>(i);
            SetButtonActive(motion_buttons_[i], active);
        }
    }

    static void SetButtonActive(QPushButton* button, bool active) {
        if (!button || button->property("active").toBool() == active) return;
        button->setProperty("active", active);
        button->style()->unpolish(button);
        button->style()->polish(button);
        button->update();
    }

    void AppendLog(const QString& message) {
        const QString timestamp = QDateTime::currentDateTime().toString("HH:mm:ss.zzz");
        log_view_->append(QString("[%1] %2").arg(timestamp, message));
    }

    MotionPublisherController* controller_ = nullptr;

    QLabel* robot_value_ = nullptr;
    QLabel* topic_value_ = nullptr;
    QLabel* pose_value_ = nullptr;
    QLabel* active_value_ = nullptr;
    QLabel* frame_value_ = nullptr;
    QLabel* root_value_ = nullptr;
    QLabel* motion_count_label_ = nullptr;
    QPushButton* pose_mode_button_ = nullptr;
    PoseVisualizationWidget* pose_view_ = nullptr;
    PoseViewMode pose_view_mode_ = PoseViewMode::PointsOnly;
    QTextEdit* log_view_ = nullptr;
    QScrollArea* motion_scroll_ = nullptr;
    QWidget* motion_container_ = nullptr;
    QGridLayout* motion_grid_ = nullptr;

    std::vector<std::pair<MotionCommand, QPushButton*>> hold_buttons_;
    std::vector<QPushButton*> motion_buttons_;
};

QString SelectTopicFromDialog(
    const std::shared_ptr<BaseRobotConfig>& config,
    bool* accepted) {
    QStringList topics;
    topics << QString::fromStdString(config->mocap_ue5_topic)
           << QString::fromStdString(config->mocap_local_topic);
#if USE_WEBCTRL
    topics << QString::fromStdString(config->mocap_ue5_web_topic);
#endif
    topics.removeDuplicates();

    return QInputDialog::getItem(
        nullptr,
        QStringLiteral("选择发布 Topic"),
        QStringLiteral("DDS Topic："),
        topics,
        0,
        false,
        accepted);
}

#endif  // USE_QT

int main(int argc, char** argv) {
    std::signal(SIGINT, HandleSignal);
    std::signal(SIGTERM, HandleSignal);

    constexpr bool kDefaultTerminalControlEnabled = false;
    constexpr bool kDefaultGamepadControlEnabled = false;
    constexpr const char* kDefaultGamepadDevice = "/dev/input/js0";
    constexpr int kDefaultGamepadDeadzone = 12000;
    constexpr const char* kDefaultTopic = "";
#if USE_QT
    constexpr bool kDefaultQtControlEnabled = false;
    constexpr bool kDefaultWebControlEnabled = false;
    constexpr const char* kDefaultWebBind = "0.0.0.0";
    constexpr int kDefaultWebPort = 8080;
    constexpr const char* kDefaultWebToken = "wlrobot";
#endif

#if USE_QT
    cxxopts::Options options("publisher_dds_controls", "Terminal, Qt, Logitech gamepad and LAN web motion controller");
#else
    cxxopts::Options options("publisher_dds_controls", "Terminal and Logitech gamepad motion controller (Qt/Web disabled at build time)");
#endif
    tools::addCommonRobotOptions(options);
    options.add_options("Control switches")
        ("terminal-control", "Enable focused terminal stdin keyboard control", cxxopts::value<bool>()->default_value(kDefaultTerminalControlEnabled ? "true" : "false")->implicit_value("true"))
        ("gamepad-control", "Enable Logitech gamepad control", cxxopts::value<bool>()->default_value(kDefaultGamepadControlEnabled ? "true" : "false")->implicit_value("true"))
        ("keyboard-device", "Deprecated and ignored; terminal control now reads the focused stdin terminal", cxxopts::value<std::string>()->default_value(""))
        ("gamepad-device", "Linux joystick device", cxxopts::value<std::string>()->default_value(kDefaultGamepadDevice))
        ("gamepad-deadzone", "Gamepad axis deadzone, 0-32767", cxxopts::value<int>()->default_value(std::to_string(kDefaultGamepadDeadzone)))
        ("topic", "DDS topic; empty means cfg->mocap_local_topic", cxxopts::value<std::string>()->default_value(kDefaultTopic));
#if USE_QT
    options.add_options("Qt/Web controls")
        ("qt-control", "Enable the local Qt control window", cxxopts::value<bool>()->default_value(kDefaultQtControlEnabled ? "true" : "false")->implicit_value("true"))
        ("web-control", "Enable LAN web control", cxxopts::value<bool>()->default_value(kDefaultWebControlEnabled ? "true" : "false")->implicit_value("true"))
        ("web-bind", "Web server bind IPv4 address", cxxopts::value<std::string>()->default_value(kDefaultWebBind))
        ("web-port", "Web server TCP port", cxxopts::value<int>()->default_value(std::to_string(kDefaultWebPort)))
        ("web-token", "Web access token; empty disables authentication", cxxopts::value<std::string>()->default_value(kDefaultWebToken));
#endif

    const auto result = options.parse(argc, argv);
    if (tools::handleCommonCliFlow(result, options)) return 0;

    const bool terminal_control = result["terminal-control"].as<bool>();
    const bool gamepad_control = result["gamepad-control"].as<bool>();
    const std::string keyboard_device = result["keyboard-device"].as<std::string>();
    const std::string gamepad_device = result["gamepad-device"].as<std::string>();
    const int gamepad_deadzone = result["gamepad-deadzone"].as<int>();
    const std::string topic_argument = result["topic"].as<std::string>();
#if USE_QT
    const bool qt_control = result["qt-control"].as<bool>();
    const bool web_control = result["web-control"].as<bool>();
    const std::string web_bind_text = result["web-bind"].as<std::string>();
    const int web_port_value = result["web-port"].as<int>();
    const std::string web_token = result["web-token"].as<std::string>();
#endif

    if (gamepad_deadzone < 0 || gamepad_deadzone > 32767) {
        FRC_CRITICAL("[Main] --gamepad-deadzone must be in 0-32767; current value = " << gamepad_deadzone);
        return -1;
    }
#if USE_QT
    if (web_control && (web_port_value <= 0 || web_port_value > 65535)) {
        FRC_CRITICAL("[Main] --web-port must be in 1-65535; current value = " << web_port_value);
        return -1;
    }

    if (!qt_control && qgetenv("QT_QPA_PLATFORM").isEmpty()) {
        qputenv("QT_QPA_PLATFORM", "offscreen");
    }
    QApplication app(argc, argv);
    app.setQuitOnLastWindowClosed(false);
    QApplication::setApplicationName("motion_control_multi_input");
    QApplication::setOrganizationName("alan_robot");
#endif

    const auto showCritical = [&](const std::string& title, const std::string& message) {
        FRC_CRITICAL("[" << title << "] " << message);
#if USE_QT
        if (qt_control) QMessageBox::critical(nullptr, QString::fromStdString(title), QString::fromStdString(message));
#endif
    };
    const auto showInformation = [&](const std::string& title, const std::string& message) {
        FRC_INFO("[" << title << "] " << message);
#if USE_QT
        if (qt_control) QMessageBox::information(nullptr, QString::fromStdString(title), QString::fromStdString(message));
#endif
    };

    if (!result.count("config")) {
        showInformation("缺少配置", "请使用 --config 指定机器人配置文件。\n\n" + options.help());
        return 0;
    }

    const std::string config_name = result["config"].as<std::string>();
    cfg = tools::loadConfig(config_name);
    if (!cfg) {
        showCritical("配置加载失败", "无法加载配置：" + config_name);
        return -1;
    }

    const std::string pose_key = PoseKeyFromRobotName(cfg->robot_name);
    if (pose_key.empty()) {
        showCritical("不支持的机器人", "robot_name=" + cfg->robot_name + "\n\n支持：unitree_g1、wlrobot_o1、engine_pm01、kepler_k2、green");
        return -1;
    }

    const std::string selected_topic = topic_argument.empty() ? cfg->mocap_local_topic : topic_argument;
    if (selected_topic.empty()) {
        showCritical("Topic 配置错误", "DDS Topic 为空，请通过 --topic 指定，或检查配置文件中的 mocap_local_topic。");
        return -1;
    }

#if USE_QT
    QHostAddress bind_address;
    const QString bind_text = QString::fromStdString(web_bind_text).trimmed();
    if (web_control && !bind_address.setAddress(bind_text)) {
        showCritical("Web 服务配置错误", std::string("--web-bind 不是有效 IP：") + bind_text.toStdString());
        return -1;
    }
#endif

    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id);
    MotionPublisherController controller(cfg, pose_key, selected_topic);
    if (!controller.Initialize()) {
        showCritical("初始化失败", "DDS Publisher 或必需动作文件初始化失败。\n请检查终端日志和 resources/data/ 目录。");
        return -1;
    }

#if USE_QT
    std::unique_ptr<MotionWebServer> web_server;
    if (web_control) {
        const QString log_message = QString("[Main] 请求开启 Web 控制；监听=%1:%2").arg(bind_text).arg(web_port_value);
        FRC_INFO(log_message.toStdString()); controller.AppendUiLog(log_message);
        web_server.reset(new MotionWebServer(&controller));
        web_server->SetToken(QString::fromStdString(web_token));
        if (!web_server->Start(bind_address, static_cast<quint16>(web_port_value))) {
            showCritical("Web 服务启动失败", QString("无法监听 %1:%2。请检查 IP 是否属于本机、端口是否被占用。")
                .arg(bind_text).arg(web_port_value).toStdString());
            controller.Shutdown();
            return -1;
        }
    } else {
        const std::string message = "[Main] Web 控制：参数设置为关闭。";
        FRC_INFO(message); controller.AppendUiLog(message);
    }
#endif

    const auto request_quit = [&]() {
        g_running.store(false);
#if USE_QT
        app.quit();
#endif
    };

    std::unique_ptr<LinuxKeyboardControl> keyboard;
    if (terminal_control) {
        {
            const std::string message = "[Main] 请求开启当前终端 stdin 键盘控制。";
            FRC_INFO(message); controller.AppendUiLog(message);
        }
        if (!keyboard_device.empty()) {
            const std::string message = "[Main] --keyboard-device=" + keyboard_device + " 已忽略；终端控制现在只读取当前聚焦终端的 stdin。";
            FRC_WARN(message); controller.AppendUiLog(message);
        }
        keyboard.reset(new LinuxKeyboardControl(&controller, request_quit));
        if (!keyboard->Start()) {
            const std::string message = "[Main] 当前 stdin 无法用于终端键盘控制；该控制方式已自动取消，其他控制继续运行。";
            FRC_WARN(message); controller.AppendUiLog(message);
            keyboard.reset();
        }
    } else {
        const std::string message = "[Main] 终端键盘控制：参数设置为关闭。";
        FRC_INFO(message); controller.AppendUiLog(message);
    }

    std::unique_ptr<LogitechGamepadControl> gamepad;
    if (gamepad_control) {
        {
            std::ostringstream stream;
            stream << "[Main] 请求开启罗技手柄控制；设备=" << gamepad_device << "；deadzone=" << gamepad_deadzone;
            const std::string message = stream.str();
            FRC_INFO(message); controller.AppendUiLog(message);
        }
        gamepad.reset(new LogitechGamepadControl(&controller, gamepad_device, gamepad_deadzone));
        if (!gamepad->Start()) {
            const std::string message = "[Main] 未找到或无法打开手柄设备 " + gamepad_device + "；罗技手柄控制已自动取消，程序继续运行其他控制方式。";
            FRC_WARN(message); controller.AppendUiLog(message);
            gamepad.reset();
        }
    } else {
        const std::string message = "[Main] 罗技手柄控制：参数设置为关闭。";
        FRC_INFO(message); controller.AppendUiLog(message);
    }

#if USE_QT
    std::unique_ptr<MotionControlWindow> window;
    if (qt_control) {
        window.reset(new MotionControlWindow(&controller));
        window->show();
        const std::string message = "[Main] Qt 窗口控制已启用。";
        FRC_SUCCESS(message); controller.AppendUiLog(message);
    } else {
        const std::string message = "[Main] Qt 窗口控制：参数设置为关闭。";
        FRC_INFO(message); controller.AppendUiLog(message);
    }
#endif

    const bool terminal_active = keyboard != nullptr;
    const bool gamepad_active = gamepad != nullptr;
#if USE_QT
    const bool web_active = web_server != nullptr;
    app.setQuitOnLastWindowClosed(qt_control && !terminal_active && !gamepad_active && !web_active);
    {
        std::ostringstream stream;
        stream << "[Main] 控制方式实际状态：terminal=" << (terminal_active ? "开启" : "关闭")
               << "；qt=" << (qt_control ? "开启" : "关闭")
               << "；gamepad=" << (gamepad_active ? "开启" : "关闭")
               << "；web=" << (web_active ? "开启" : "关闭");
        const std::string message = stream.str();
        FRC_HIGHLIGHT(message); controller.AppendUiLog(message);
    }
    {
        std::ostringstream stream;
        stream << "[Main] 运行参数：Topic=" << selected_topic
               << "；Keyboard=" << (terminal_control ? "focused-stdin" : "disabled")
               << "；Gamepad=" << gamepad_device
               << "；Deadzone=" << gamepad_deadzone
               << "；Web=" << (web_control ? web_bind_text : "disabled")
               << ":" << (web_control ? std::to_string(web_port_value) : "-")
               << "；Token=" << (web_control ? (web_token.empty() ? "未启用" : "已启用") : "-");
        const std::string message = stream.str();
        FRC_INFO(message); controller.AppendUiLog(message);
    }
    if (!terminal_active && !qt_control && !gamepad_active && !web_active) {
        const std::string message = "[Main] 四种控制方式当前均不可用或已关闭；程序只会持续发布 idle。";
        FRC_WARN(message); controller.AppendUiLog(message);
    }
#else
    {
        std::ostringstream stream;
        stream << "[Main] USE_QT=0：Qt 窗口控制和 Web 控制已在编译期关闭；terminal="
               << (terminal_active ? "开启" : "关闭")
               << "；gamepad=" << (gamepad_active ? "开启" : "关闭");
        const std::string message = stream.str();
        FRC_HIGHLIGHT(message); controller.AppendUiLog(message);
    }
    if (!terminal_active && !gamepad_active) {
        const std::string message = "[Main] Terminal 和 Gamepad 当前均不可用或已关闭；程序只会持续发布 idle。";
        FRC_WARN(message); controller.AppendUiLog(message);
    }
#endif

#if USE_QT
    QTimer poll_timer;
    poll_timer.setInterval(2);
    poll_timer.setTimerType(Qt::PreciseTimer);
    QObject::connect(&poll_timer, &QTimer::timeout, &app, [&]() {
        controller.Poll();
        if (keyboard) keyboard->Poll();
        if (gamepad) gamepad->Poll();
        if (!g_running.load()) app.quit();
    });
    poll_timer.start();
    const int exit_code = app.exec();
#else
    while (g_running.load()) {
        controller.Poll();
        if (keyboard) keyboard->Poll();
        if (gamepad) gamepad->Poll();
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    const int exit_code = 0;
#endif

    if (gamepad) gamepad->Stop();
    if (keyboard) keyboard->Stop();
#if USE_QT
    if (web_server) web_server->Stop();
#endif
    controller.Shutdown();
    FRC_INFO("[Main] Exiting multi-input controller; total published frames = " << frame_idx);
    return exit_code;
}