#include "config/BaseRobotConfig.h"
#include "custom/robot/channel/channel_publisher.hpp"
#include "tasks/utils/mocap/MocapUEMsg.h"
#include "utility/cxxopts.hpp"
#include "utility/logger.h"
#include "utility/tools.h"

#include <utility/rapidjson/istreamwrapper.h>
#include <utility/rapidjson/reader.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cerrno>
#include <csignal>
#include <cctype>
#include <cstdint>
#include <cstring>
#include <dirent.h>
#include <fstream>
#include <future>
#include <memory>
#include <string>
#include <sys/stat.h>
#include <thread>
#include <utility>
#include <vector>

using namespace rapidjson;
namespace custom = alan::robot::channel;

namespace {

// -----------------------------------------------------------------------------
// 只保留本程序真正需要的配置
// -----------------------------------------------------------------------------
constexpr const char* kMotionDirectory =
    "/media/mc/51a77323-8522-491a-bc12-5bbd6a64cf63/home/mc1t/Desktop/work/resources/data/model_in_out/f2";

constexpr std::size_t kSourceJointCount = 23;
constexpr std::size_t kOutputJointCount = 15;
constexpr std::size_t kValuesPerJoint = 7;

// 沿用原程序的 23 -> 15 点映射。
constexpr std::array<std::size_t, kOutputJointCount> kSelected15From23 = {
    0, 1, 2, 3, 4, 5, 6, 7, 8, 13, 14, 15, 17, 18, 19
};

std::atomic<bool> g_running{true};

void HandleSignal(int) {
    g_running.store(false);
}

std::string PoseKeyFromRobotName(const std::string& robot_name) {
    if (robot_name == "unitree_g1") return "g1_29dof";
    if (robot_name == "wlrobot_o1") return "o1_29dof";
    if (robot_name == "engine_pm01") return "pm01_23dof";
    if (robot_name == "kepler_k2") return "k2_28dof";
    if (robot_name == "sber_green") return "green_27dof";
    return {};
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
    struct stat st {};
    return ::stat(path.c_str(), &st) == 0 && S_ISREG(st.st_mode);
}

bool IsAllDigits(const std::string& value) {
    if (value.empty()) return false;
    for (unsigned char c : value) {
        if (!std::isdigit(c)) return false;
    }
    return true;
}

// 支持两种“纯整数文件名”的常见形式：
//   12345.json
//   12345
// 对于 12345.json，真正用于 fps 字段的是 stem: 12345。
bool ParseNumericFilename(const std::string& filename, int64_t* id) {
    if (!id) return false;

    std::string numeric_part = filename;
    if (EndsWith(numeric_part, ".json")) {
        numeric_part.resize(numeric_part.size() - 5);
    }

    if (!IsAllDigits(numeric_part)) return false;

    try {
        std::size_t parsed = 0;
        const long long value = std::stoll(numeric_part, &parsed, 10);
        if (parsed != numeric_part.size() || value < 0) return false;
        *id = static_cast<int64_t>(value);
        return true;
    } catch (...) {
        return false;
    }
}

struct MotionFileEntry {
    int64_t file_id = 0;          // 文件名转成的整数，最终写入 MocapUE_Msg::fps
    std::string filename;
    std::string absolute_path;
};

std::vector<MotionFileEntry> DiscoverMotionFiles() {
    std::vector<MotionFileEntry> result;

    DIR* dir = ::opendir(kMotionDirectory);
    if (!dir) {
        FRC_CRITICAL("[Discover] Cannot open directory: " << kMotionDirectory
                     << ", error=" << std::strerror(errno));
        return result;
    }

    while (dirent* entry = ::readdir(dir)) {
        const std::string filename(entry->d_name);
        if (filename == "." || filename == "..") continue;

        int64_t file_id = 0;
        if (!ParseNumericFilename(filename, &file_id)) {
            continue;
        }

        const std::string path = JoinPath(kMotionDirectory, filename);
        if (!IsRegularFile(path)) continue;

        result.push_back(MotionFileEntry{file_id, filename, path});
    }

    ::closedir(dir);

    std::sort(result.begin(), result.end(),
              [](const MotionFileEntry& a, const MotionFileEntry& b) {
                  if (a.file_id != b.file_id) return a.file_id < b.file_id;
                  return a.filename < b.filename;
              });

    return result;
}

// -----------------------------------------------------------------------------
// 23 点 motion 文件加载
// -----------------------------------------------------------------------------
struct PoseFrame23 {
    std::array<float, kSourceJointCount * 3> xyz{};
    std::array<float, kSourceJointCount * 4> wxyz{};
};

struct MotionClip {
    int64_t file_id = 0;
    std::string filename;
    std::string absolute_path;

    // 只用于控制真正的播放速度，不写入消息 fps。
    float playback_fps = 50.0f;

    std::vector<PoseFrame23> frames;
};

class MotionFileSaxHandler
    : public BaseReaderHandler<UTF8<>, MotionFileSaxHandler> {
public:
    MotionFileSaxHandler(MotionClip* clip, std::string pose_key)
        : clip_(clip), pose_key_(std::move(pose_key)) {
        frame_values_.reserve(kSourceJointCount * kValuesPerJoint);
    }

    bool Key(const char* str, SizeType len, bool) {
        current_key_.assign(str, len);
        return true;
    }

    bool StartObject() {
        ++object_depth_;
        if (target_object_depth_ < 0 && current_key_ == pose_key_) {
            target_object_depth_ = object_depth_;
        }
        return true;
    }

    bool EndObject(SizeType) {
        if (target_object_depth_ >= 0 && object_depth_ == target_object_depth_) {
            target_object_depth_ = -1;
            poses_array_depth_ = -1;
            in_frame_array_ = false;
            frame_values_.clear();
        }
        --object_depth_;
        return true;
    }

    bool StartArray() {
        ++array_depth_;

        if (target_object_depth_ >= 0 &&
            poses_array_depth_ < 0 &&
            current_key_ == "mocap") {
            poses_array_depth_ = array_depth_;
            found_target_poses_ = true;
            return true;
        }

        if (poses_array_depth_ >= 0 &&
            array_depth_ == poses_array_depth_ + 1) {
            in_frame_array_ = true;
            frame_values_.clear();
        }

        return true;
    }

    bool EndArray(SizeType) {
        if (in_frame_array_ &&
            poses_array_depth_ >= 0 &&
            array_depth_ == poses_array_depth_ + 1) {
            if (!BuildFrame()) return false;
            in_frame_array_ = false;
            frame_values_.clear();
        } else if (poses_array_depth_ >= 0 &&
                   array_depth_ == poses_array_depth_) {
            poses_array_depth_ = -1;
        }

        --array_depth_;
        return true;
    }

    bool Double(double value) { return HandleNumber(value); }
    bool Int(int value) { return HandleNumber(static_cast<double>(value)); }
    bool Uint(unsigned value) { return HandleNumber(static_cast<double>(value)); }
    bool Int64(int64_t value) { return HandleNumber(static_cast<double>(value)); }
    bool Uint64(uint64_t value) { return HandleNumber(static_cast<double>(value)); }

    bool IsValid() const { return valid_; }
    bool FoundTargetPoses() const { return found_target_poses_; }
    const std::string& ErrorMessage() const { return error_message_; }

private:
    bool HandleNumber(double value) {
        // 原 motion 格式里的播放帧率字段，仍然只用来决定发送节拍。
        if (!in_frame_array_ && current_key_ == "mocap framrate") {
            clip_->playback_fps = static_cast<float>(value);
            if (clip_->playback_fps <= 0.0f) clip_->playback_fps = 50.0f;
            return true;
        }

        if (in_frame_array_) {
            frame_values_.push_back(static_cast<float>(value));
        }
        return true;
    }

    bool BuildFrame() {
        constexpr std::size_t kExpected =
            kSourceJointCount * kValuesPerJoint;  // 23 * 7 = 161

        if (frame_values_.size() != kExpected) {
            valid_ = false;
            error_message_ =
                "invalid 23-point frame: expected " +
                std::to_string(kExpected) + " values, got " +
                std::to_string(frame_values_.size());
            return false;
        }

        PoseFrame23 frame{};

        for (std::size_t joint = 0; joint < kSourceJointCount; ++joint) {
            const std::size_t src = joint * kValuesPerJoint;
            const std::size_t xyz = joint * 3;
            const std::size_t wxyz = joint * 4;

            frame.xyz[xyz + 0] = frame_values_[src + 0];
            frame.xyz[xyz + 1] = frame_values_[src + 1];
            frame.xyz[xyz + 2] = frame_values_[src + 2];

            frame.wxyz[wxyz + 0] = frame_values_[src + 3];
            frame.wxyz[wxyz + 1] = frame_values_[src + 4];
            frame.wxyz[wxyz + 2] = frame_values_[src + 5];
            frame.wxyz[wxyz + 3] = frame_values_[src + 6];
        }

        clip_->frames.emplace_back(std::move(frame));
        return true;
    }

private:
    MotionClip* clip_ = nullptr;
    std::string pose_key_;
    std::string current_key_;

    int object_depth_ = 0;
    int array_depth_ = 0;
    int target_object_depth_ = -1;
    int poses_array_depth_ = -1;

    bool in_frame_array_ = false;
    bool found_target_poses_ = false;
    bool valid_ = true;
    std::string error_message_;
    std::vector<float> frame_values_;
};

std::unique_ptr<MotionClip> LoadMotionClip(
    const MotionFileEntry& file,
    const std::string& pose_key) {

    auto clip = std::make_unique<MotionClip>();
    clip->file_id = file.file_id;
    clip->filename = file.filename;
    clip->absolute_path = file.absolute_path;
    clip->playback_fps = 50.0f;

    std::ifstream input(file.absolute_path);
    if (!input.is_open()) {
        FRC_ERROR("[Load] Failed to open: " << file.absolute_path);
        return nullptr;
    }

    IStreamWrapper stream(input);
    Reader reader;
    MotionFileSaxHandler handler(clip.get(), pose_key);
    const ParseResult parse_result = reader.Parse(stream, handler);

    if (!parse_result) {
        FRC_ERROR("[Load] Parse failed: " << file.absolute_path
                  << ", code=" << static_cast<int>(parse_result.Code())
                  << ", offset=" << parse_result.Offset()
                  << (handler.ErrorMessage().empty()
                          ? ""
                          : ", detail=" + handler.ErrorMessage()));
        return nullptr;
    }

    if (!handler.IsValid()) {
        FRC_ERROR("[Load] Invalid file: " << file.absolute_path
                  << ", detail=" << handler.ErrorMessage());
        return nullptr;
    }

    if (!handler.FoundTargetPoses()) {
        FRC_ERROR("[Load] Cannot find " << pose_key
                  << ".poses in " << file.absolute_path);
        return nullptr;
    }

    if (clip->frames.empty()) {
        FRC_ERROR("[Load] No frames in: " << file.absolute_path);
        return nullptr;
    }

    FRC_INFO("[Load] Ready: file=" << clip->filename
             << ", id=" << clip->file_id
             << ", frames=" << clip->frames.size()
             << ", playback_fps=" << clip->playback_fps);

    return clip;
}

struct LoadedClip {
    std::size_t file_index = 0;
    std::unique_ptr<MotionClip> clip;
};

// 从 start_index 开始找下一个可正常加载的 motion。
// 某个文件坏掉时直接跳过，不中断整个批量任务。
LoadedClip LoadNextValidClip(
    const std::vector<MotionFileEntry>& files,
    std::size_t start_index,
    const std::string& pose_key) {

    for (std::size_t i = start_index;
         i < files.size() && g_running.load();
         ++i) {
        auto clip = LoadMotionClip(files[i], pose_key);
        if (clip) {
            return LoadedClip{i, std::move(clip)};
        }
        FRC_WARN("[Load] Skip invalid file: " << files[i].absolute_path);
    }

    return LoadedClip{files.size(), nullptr};
}

// -----------------------------------------------------------------------------
// 23 -> 15 + DDS 发布
// -----------------------------------------------------------------------------
MocapUE_Msg BuildOutputMessage(
    const MotionClip& clip,
    const PoseFrame23& frame,
    int64_t timestamp) {

    MocapUE_Msg msg{};

    // 按要求：fps 不再表示播放帧率，而是文件名整数。
    msg.fps = static_cast<float>(clip.file_id);
    msg.timestamp = timestamp;

    for (std::size_t dst_joint = 0;
         dst_joint < kSelected15From23.size();
         ++dst_joint) {
        const std::size_t src_joint = kSelected15From23[dst_joint];

        const std::size_t src_xyz = src_joint * 3;
        const std::size_t dst_xyz = dst_joint * 3;
        msg.xyz[dst_xyz + 0] = frame.xyz[src_xyz + 0];
        msg.xyz[dst_xyz + 1] = frame.xyz[src_xyz + 1];
        msg.xyz[dst_xyz + 2] = frame.xyz[src_xyz + 2];

        const std::size_t src_wxyz = src_joint * 4;
        const std::size_t dst_wxyz = dst_joint * 4;
        msg.wxyz[dst_wxyz + 0] = frame.wxyz[src_wxyz + 0];
        msg.wxyz[dst_wxyz + 1] = frame.wxyz[src_wxyz + 1];
        msg.wxyz[dst_wxyz + 2] = frame.wxyz[src_wxyz + 2];
        msg.wxyz[dst_wxyz + 3] = frame.wxyz[src_wxyz + 3];
    }

    // MocapUE_Msg msg{} 已经把 fingers[15] 清零。
    return msg;
}

std::chrono::steady_clock::duration FramePeriod(float fps) {
    if (fps <= 0.0f) fps = 50.0f;
    return std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(1.0 / static_cast<double>(fps)));
}

void PlayClip(
    const MotionClip& clip,
    bool is_first_played_file,
    custom::ChannelPublisher<MocapUE_Msg>& publisher) {

    if (clip.frames.empty()) return;

    const float playback_fps =
        clip.playback_fps > 0.0f ? clip.playback_fps : 50.0f;
    const auto period = FramePeriod(playback_fps);

    const double hold_seconds = is_first_played_file ? 10.0 : 2.0;

    FRC_INFO("[Play] Start file=" << clip.filename
             << ", message.fps(file_id)=" << clip.file_id
             << ", playback_fps=" << playback_fps
             << ", hold_first_frame=" << hold_seconds << "s");

    // 1) 每个文件正式播放前，持续发布第一帧。
    //    第一个有效文件：10 秒；其余：2 秒。
    //    整个保持阶段 timestamp = -1。
    {
        const auto start = std::chrono::steady_clock::now();
        const auto deadline =
            start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                        std::chrono::duration<double>(hold_seconds));

        auto next_tick = start;
        MocapUE_Msg hold_msg =
            BuildOutputMessage(clip, clip.frames.front(), -1);

        while (g_running.load() && next_tick < deadline) {
            publisher.Write(hold_msg);
            next_tick += period;
            std::this_thread::sleep_until(next_tick);
        }
    }

    if (!g_running.load()) return;

    // 2) 正式从第一帧重新播放。
    //    每个文件自己的 timestamp 都从 0 开始：0,1,2,3,...
    auto next_tick = std::chrono::steady_clock::now();

    for (std::size_t i = 0;
         i < clip.frames.size() && g_running.load();
         ++i) {
        MocapUE_Msg msg =
            BuildOutputMessage(clip, clip.frames[i], static_cast<int64_t>(i));
        publisher.Write(msg);

        // 保证最后一帧也完整保持一个 frame period，再进入下一个文件。
        next_tick += period;
        std::this_thread::sleep_until(next_tick);
    }

    FRC_INFO("[Play] Finished file=" << clip.filename);
}

}  // namespace

int main(int argc, char** argv) {
    std::signal(SIGINT, HandleSignal);
    std::signal(SIGTERM, HandleSignal);

    // 只保留原项目已有的通用 config 加载方式。
    ProgramOptions opts;
    cxxopts::Options options(
        "batch_motion_player",
        "Sequential 23-point motion -> 15-point MocapUE_Msg player");
    tools::addCommonRobotOptions(options);

    const auto result = options.parse(argc, argv);
    if (tools::handleCommonCliFlow(result, options)) return 0;
    if (!tools::getCommonOpts(opts, result)) return -1;

    if (!result.count("config")) {
        FRC_CRITICAL("[Main] --config is required.\n" << options.help());
        return -1;
    }

    const std::string config_name = result["config"].as<std::string>();
    auto cfg = tools::loadConfig(config_name);
    if (!cfg) {
        FRC_CRITICAL("[Main] Failed to load config: " << config_name);
        return -1;
    }

    tools::adjustConfigByOpts(cfg, opts);

    const std::string pose_key = PoseKeyFromRobotName(cfg->robot_name);
    if (pose_key.empty()) {
        FRC_CRITICAL("[Main] Unsupported robot_name=" << cfg->robot_name);
        return -1;
    }

    if (cfg->mocap_local_topic.empty()) {
        FRC_CRITICAL("[Main] cfg->mocap_local_topic is empty");
        return -1;
    }

    // 这里只初始化 Mocap publisher 真正需要的 ChannelFactory。
    custom::ChannelFactory::Instance()->Init(cfg->local_mocap_domain_id);

    custom::ChannelPublisher<MocapUE_Msg> publisher(
        cfg->mocap_local_topic.c_str(),
        &MocapUE_Msg_desc);
    publisher.InitChannel();

    // 这里只扫描文件名和路径，不加载所有 motion 数据。
    const std::vector<MotionFileEntry> files = DiscoverMotionFiles();
    if (files.empty()) {
        FRC_CRITICAL("[Main] No numeric motion files found in "
                     << kMotionDirectory);
        return -1;
    }

    FRC_INFO("[Main] Found " << files.size()
             << " numeric motion files in " << kMotionDirectory);

    // 第一个文件必须先有，才能开始播放。
    LoadedClip current = LoadNextValidClip(files, 0, pose_key);
    if (!current.clip) {
        FRC_CRITICAL("[Main] No valid 23-point motion file could be loaded");
        return -1;
    }

    std::size_t played_count = 0;

    while (g_running.load() && current.clip) {
        // 当前文件一准备好，就立刻并行加载“下一个有效文件”。
        // 所以当前文件的 10s/2s 首帧保持时间也被用来预加载下一份数据。
        std::future<LoadedClip> next_future;
        const std::size_t next_start = current.file_index + 1;
        const bool has_more_candidates = next_start < files.size();

        if (has_more_candidates) {
            next_future = std::async(
                std::launch::async,
                [&files, next_start, pose_key]() {
                    return LoadNextValidClip(files, next_start, pose_key);
                });
        }

        PlayClip(*current.clip, played_count == 0, publisher);
        ++played_count;

        // 当前文件播完立即释放，内存里不累计历史 motion。
        current.clip.reset();

        if (!g_running.load()) break;
        if (!has_more_candidates) break;

        // 正常情况下这里的 next_future 已经提前加载完；
        // 如果磁盘/JSON 解析比当前 motion 播放还慢，这里才会短暂等待。
        current = next_future.get();
    }

    FRC_INFO("[Main] Finished. played_files=" << played_count);
    return 0;
}