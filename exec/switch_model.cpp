#include <sys/wait.h>
#include <pty.h>

#if USE_ORINDEC
#include <orin_libdec.h>
#endif
#include "config/BaseRobotConfig.h"
#include "utility/cxxopts.hpp"
#include "utility/tools.h"
#include "client/body_pose.h"
#include "client/status_GAE.h"
#include "client/log_GAE.h"

#include "client/msg/FaultCodeMsg.h"
#include "client/msg/InferenceMsg.h"
#include "client/msg/LogGAEMsg.h"
#include "client/msg/ModelSwitchMsg.h"
#include "client/msg/SpecCmdsMsg.h"
#include "client/msg/WebCmdsMsg.h"
#include "client/msg/GAERobotStatusMsg.h"
#if USE_CLOSEDLOOP
#include "client/msg/ModelListMsgV2.h"
#else
#include "client/msg/ModelListMsg.h"
#endif

#include "custom/robot/channel/channel_publisher.hpp"
#include "custom/robot/channel/channel_subscriber.hpp"
namespace custom = alan::robot::channel;
namespace fs = std::filesystem;

std::mutex web_cmds_mutex;

struct ModelTmp {
    std::int32_t id;
    std::string publish_name;
    std::string config_name;
    std::string version;
    std::string description;
    std::string bone_version;
};
std::vector<ModelTmp> models;
WR_GAE_GAERobotStatus_Msg GAE_status_msg;

cxxopts::ParseResult g_result;
std::shared_ptr<BaseRobotConfig> cfg = nullptr;
std::shared_ptr<LogGAE> log_GAE = nullptr;
std::shared_ptr<GAERobotStatus> status_GAE = nullptr;
std::shared_ptr<BodyPose> body_pose = nullptr;

std::unique_ptr<custom::ChannelSubscriber<WR_GAE_ModelList_Msg>> model_list_sub;
std::unique_ptr<custom::ChannelPublisher<WR_GAE_ModelList_Msg>> model_list_response_pub; 
std::unique_ptr<custom::ChannelSubscriber<WR_GAE_ModelSwitch_Msg>> model_switch_sub;
std::unique_ptr<custom::ChannelPublisher<WR_GAE_FaultCode_Msg>> fault_code_pub; 
std::unique_ptr<custom::ChannelPublisher<WR_GAE_WebCmds_Msg>> web_cmds_response_pub; 
std::unique_ptr<custom::ChannelPublisher<WR_GAE_Inference_Msg>> inference_pub; 

std::atomic<bool> is_running{false};
pid_t model_pid = -1;
int pty_master_fd = -1;
int pty_slave_fd  = -1;

// PTY 读取线程只负责读取和拆行；日志处理放到独立 worker 中。
// 队列达到上限时删除最旧日志，避免日志处理速度跟不上时无限占用内存。
constexpr std::size_t MAX_LOG_QUEUE_SIZE = 4096;

struct LogQueueItem {
    uint64_t generation;
    std::string line;
};

std::mutex log_queue_mutex;
std::condition_variable log_queue_cv;
std::deque<LogQueueItem> log_queue;
std::atomic<uint64_t> process_generation{0};
std::atomic<uint64_t> dropped_log_count{0};

void EnqueueLogLine(uint64_t generation, std::string&& line) {
    {
        std::lock_guard<std::mutex> lock(log_queue_mutex);
        if (log_queue.size() >= MAX_LOG_QUEUE_SIZE) {
            log_queue.pop_front();  // 队列满：删除最旧日志
            dropped_log_count.fetch_add(1, std::memory_order_relaxed);
        }
        log_queue.push_back(LogQueueItem{generation, std::move(line)});
    }
    log_queue_cv.notify_one();
}

void ClearPendingLogLines() {
    std::lock_guard<std::mutex> lock(log_queue_mutex);
    log_queue.clear();
}

// Execute command and return output
std::string exec_cmd(const std::string &cmd) {
    std::array<char, 256> buffer{};
    std::string result;
    FILE *pipe = popen(cmd.c_str(), "r");
    if (!pipe) return "";
    while (fgets(buffer.data(), buffer.size(), pipe)) {
        result += buffer.data();
    }
    pclose(pipe);
    return result;
}

bool update_cyclone_interface() {
    // ---------- 1. choose interfaces ----------
    std::string iface2in;
    std::string iface2out;

    if (g_result["interface2in"].count()) {
        iface2in = g_result["interface2in"].as<std::string>();
        FRC_INFO("[switch_model.update_cyclone_interface] Using predefined interface2in: " << iface2in);
    }

    if (g_result["interface2out"].count()) {
        iface2out = g_result["interface2out"].as<std::string>();
        FRC_INFO("[switch_model.update_cyclone_interface] Using predefined interface2out: " << iface2out);
    }

    // interface2in 或 interface2out 中任意一个没有配置时，
    // 使用之前的逻辑自动寻找已连接且名称最短的有线网卡。
    while (iface2in.empty() || iface2out.empty()) {
        std::string output = exec_cmd(
            "for d in /sys/class/net/*; do "
            "iface=$(basename \"$d\"); "
            "[ -e \"$d/device\" ] || continue; "
            "[ \"$(cat \"$d/type\" 2>/dev/null)\" = \"1\" ] || continue; "
            "[ \"$(cat \"$d/carrier\" 2>/dev/null)\" = \"1\" ] || continue; "
            "ip -o -4 addr show dev \"$iface\" scope global | grep -q . || continue; "
            "echo \"$iface\"; "
            "done"
        );
        FRC_INFO("[switch_model.update_cyclone_interface] ethernet:connected output: " << output);

        std::istringstream iss(output);
        std::string line;
        std::string auto_iface;

        while (std::getline(iss, line)) {
            if (line.empty()) {
                continue;
            }
            // 保持之前的逻辑：选择名称最短的已连接有线网卡
            if (auto_iface.empty() || line.size() < auto_iface.size()) {
                auto_iface = line;
            }
        }

        if (auto_iface.empty()) {
            FRC_ERROR( "[switch_model.update_cyclone_interface] predefine:interface_not_found" );
            if (log_GAE) {
                log_GAE->publisher( "[60100010] Ethernet interface not found, retrying in 2 seconds...", 3 );
            }
            std::this_thread::sleep_for(std::chrono::seconds(2));
            continue;
        }

        // 谁没有配置，就给谁赋自动检测到的网卡
        if (iface2in.empty()) {
            iface2in = auto_iface;
            FRC_INFO("[switch_model.update_cyclone_interface] Automatically chosen interface2in: " << iface2in );
        }
        if (iface2out.empty()) {
            iface2out = auto_iface;
            FRC_INFO( "[switch_model.update_cyclone_interface] Automatically chosen interface2out: " << iface2out );
        }
    }

    // ---------- 2. Resolve program path ----------
    fs::path exec_path;

    try {
        exec_path = fs::canonical("/proc/self/exe");
    } catch (const std::exception &e) {
        FRC_ERROR( "[switch_model.update_cyclone_interface] predefine:failed_get_program_path: " << e.what() );
        if (log_GAE) {
            log_GAE->publisher( "[60100100] Failed to get program path: " + std::string(e.what()), 3 );
        }
        return false;
    }

    fs::path script_dir = exec_path.parent_path();
    fs::path p1 = (script_dir / "../etc/cyclonedds_webctrl.xml").lexically_normal();
    fs::path p2 = (script_dir / "../setup/etc/cyclonedds_webctrl.xml").lexically_normal();
    fs::path cyclone_path;

    if (fs::exists(p1)) {
        cyclone_path = p1;
    } else if (fs::exists(p2)) {
        cyclone_path = p2;
    } else {
        FRC_ERROR("[switch_model.update_cyclone_interface] no valid CycloneDDS config found. tried: " << p1 << " and " << p2 );
        if (log_GAE) {
            log_GAE->publisher( "[60100101] CycloneDDS config not found: " + p1.string() + " or " + p2.string(), 3 );
        }
        return false;
    }
    std::string cyclone_file = cyclone_path.string();
      
    // ---------- 3. Open CycloneDDS XML ----------
    std::ifstream in(cyclone_file);

    if (!in.is_open()) {
        FRC_ERROR( "[switch_model.update_cyclone_interface] predefine:unable_open_CycloneDDS_file: " << cyclone_file );
        if (log_GAE) {
            log_GAE->publisher("[60100101] Unable to open CycloneDDS file: " + cyclone_file, 3);
        }
        return false;
    }

    std::stringstream buffer;
    buffer << in.rdbuf();

    std::string content = buffer.str();
    in.close();

    // ---------- 4. Update Domain Id="0" ----------
    // Domain 0 使用 interface2in
    std::regex domain0_regex( R"((<Domain\s+Id\s*=\s*"0"[^>]*>[\s\S]*?<NetworkInterface\s+[^>]*name\s*=\s*")[^"]*("))" );
    if (!std::regex_search(content, domain0_regex)) {
        FRC_ERROR("[switch_model.update_cyclone_interface] Domain Id=\"0\" NetworkInterface not found" );
        if (log_GAE) {
            log_GAE->publisher("[60100103] Domain Id=\"0\" NetworkInterface not found in: " + cyclone_file, 3 );
        }
        return false;
    }
    content = std::regex_replace(content, domain0_regex, "$1" + iface2in + "$2", std::regex_constants::format_first_only );

    // ---------- 5. Update Domain Id="1" ----------
    // Domain 1 使用 interface2out
    std::regex domain1_regex(R"((<Domain\s+Id\s*=\s*"1"[^>]*>[\s\S]*?<NetworkInterface\s+[^>]*name\s*=\s*")[^"]*("))");
    if (!std::regex_search(content, domain1_regex)) {
        FRC_ERROR("[switch_model.update_cyclone_interface] Domain Id=\"1\" NetworkInterface not found");
        if (log_GAE) { log_GAE->publisher("[60100104] Domain Id=\"1\" NetworkInterface not found in: " + cyclone_file, 3);
        }
        return false;
    }
    content = std::regex_replace(content, domain1_regex, "$1" + iface2out + "$2", std::regex_constants::format_first_only );

    // ---------- 6. Write CycloneDDS XML ----------
    std::ofstream out(cyclone_file);
    if (!out.is_open()) {
        FRC_ERROR("[switch_model.update_cyclone_interface] predefine:unable_write_CycloneDDS_file: " << cyclone_file);
        if (log_GAE) {
            log_GAE->publisher("[60100102] Unable to write CycloneDDS file: " + cyclone_file, 3);
        }
        return false;
    }
    out << content;
    if (!out.good()) {
        FRC_ERROR("[switch_model.update_cyclone_interface] Failed while writing CycloneDDS file: " << cyclone_file);
        if (log_GAE) {
            log_GAE->publisher("[60100102] Failed while writing CycloneDDS file: " + cyclone_file, 3);
        }
        out.close();
        return false;
    }
    out.close();

    // ---------- 7. Set environment variable ----------
    if (setenv("CYCLONEDDS_URI", cyclone_file.c_str(), 1) != 0) {
        FRC_ERROR("[switch_model.update_cyclone_interface] Failed to set CYCLONEDDS_URI");
        if (log_GAE) {
            log_GAE->publisher("[60100105] Failed to set CYCLONEDDS_URI: " + cyclone_file, 3);
        }
        return false;
    }

    FRC_INFO("[switch_model.update_cyclone_interface] CycloneDDS Domain 0 interface updated to: " << iface2in);
    FRC_INFO("[switch_model.update_cyclone_interface] CycloneDDS Domain 1 interface updated to: " << iface2out);
    FRC_INFO("[switch_model.update_cyclone_interface] CYCLONEDDS_URI = " << cyclone_file);
    return true;
}

void ProcessLogLine(std::string& line, uint64_t generation) {
    bool is_pub_log = true;
    // ========== 1. 杀死程序指令解析 ==========
    if (line.find("[60100032]") != std::string::npos || line.find("[60100033]") != std::string::npos || line.find("[60100035]") != std::string::npos) {
        // 异步处理后必须再次确认这条控制日志仍属于当前子进程，
        // 否则旧日志可能误杀刚刚启动的新进程。
        if (generation != process_generation.load(std::memory_order_relaxed)) {
            return;
        }

        const pid_t pid_to_kill = model_pid;
        if (pid_to_kill > 0) {
            kill(-pid_to_kill, SIGKILL);
            int status;
            waitpid(pid_to_kill, &status, 0);
        }

        // waitpid 期间如果已经切换了进程，就不要再碰新的 PTY / 状态。
        if (generation != process_generation.load(std::memory_order_relaxed)) {
            return;
        }

        if (pty_master_fd >= 0) {
            close(pty_master_fd);
            pty_master_fd = -1;
        }
        is_running.store(false);
        model_pid = -1;

        // 当前进程已经结束，丢弃队列里属于该进程的剩余旧日志。
        process_generation.fetch_add(1, std::memory_order_relaxed);
        ClearPendingLogLines();

        GAE_status_msg.state = WR_GAE_GAERobotStatus_MODEL_ERROR;
    }

    // ========== 2. 计算日志级别 ==========
    int level = 1;
    if (line.find("[HIGHLIGHT") != std::string::npos) level = 4;
    else if (line.find("[CRITICAL") != std::string::npos) { level = 3;
        std::regex code_regex(R"(\[(60100[0-9]{3})\]\s?)");
        std::smatch match;
        if (std::regex_search(line, match, code_regex)) {
            uint32_t code = std::stoul(match[1].str(), nullptr, 10);
            WR_GAE_FaultCode_Msg fault_code_msg_ = {};
            fault_code_msg_.level = 3;
            fault_code_msg_.code = code;
            fault_code_pub->Write(fault_code_msg_);
        }
        line = std::regex_replace(line, code_regex, "");
    }
    else if (line.find("[ERROR") != std::string::npos) { level = 3;
        std::regex code_regex(R"(\[(60100[0-9]{3})\]\s?)");
        std::smatch match;
        if (std::regex_search(line, match, code_regex)) {
            uint32_t code = std::stoul(match[1].str(), nullptr, 10);
            WR_GAE_FaultCode_Msg fault_code_msg_ = {};
            fault_code_msg_.level = 2;
            fault_code_msg_.code = code;
            fault_code_pub->Write(fault_code_msg_);
        }
        line = std::regex_replace(line, code_regex, "");
    }
    else if (line.find("[WARN") != std::string::npos) { level = 2;
        std::regex code_regex(R"(\[(60100[0-9]{3})\]\s?)");
        std::smatch match;
        if (std::regex_search(line, match, code_regex)) {
            uint32_t code = std::stoul(match[1].str(), nullptr, 10);
            WR_GAE_FaultCode_Msg fault_code_msg_ = {};
            fault_code_msg_.level = 1;
            fault_code_msg_.code = code;
            fault_code_pub->Write(fault_code_msg_);
        }
        line = std::regex_replace(line, code_regex, "");
    }
    else if (line.find("[INFO") != std::string::npos) level = 1;

    // ========== 3. 业务消息解析 ==========
    const auto now_ts = static_cast<int32_t>(std::chrono::system_clock::to_time_t(
            std::chrono::system_clock::now()));
    if (line.find("[60110010]") != std::string::npos) {
        is_pub_log = false;
        WR_GAE_Inference_Msg inference_msg;
        line.erase(line.find("[60110010]"), 10);
        std::regex rgx(
            R"(AVG:\s*([0-9.]+)\s*ms\s*\|\s*STDDEV:\s*([0-9.]+)\s*ms)");
        std::smatch match;
        if (std::regex_search(line, match, rgx) && match.size() == 3) {
            inference_msg.latency = std::stod(match[1].str());
            inference_msg.stddev  = std::stod(match[2].str());
        }
        inference_msg.timestamp = now_ts;
        inference_pub->Write(inference_msg);
    } else if (line.find("[60110002]") != std::string::npos) {
        WR_GAE_WebCmds_Msg msg;
        line.erase(line.find("[60110002]"), 10);
        msg.cmds = WR_GAE_WebCmds_HOLD_POSITION;
        msg.timestamp = now_ts;
        std::thread([=] {
            for (int i = 0; i < 10; ++i) {
                std::lock_guard<std::mutex> lock(web_cmds_mutex);
                web_cmds_response_pub->Write(msg);
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
        }).detach();
    } else if (line.find("[60110003]") != std::string::npos) {
        WR_GAE_WebCmds_Msg msg;
        line.erase(line.find("[60110003]"), 10);
        msg.cmds = WR_GAE_WebCmds_RELEASE_POSITION;
        msg.timestamp = now_ts;
        std::thread([=] {
            for (int i = 0; i < 10; ++i) {
                std::lock_guard<std::mutex> lock(web_cmds_mutex);
                web_cmds_response_pub->Write(msg);
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
        }).detach();
    } else if (line.find("[60120001]") != std::string::npos) {
        is_pub_log = false;
        line.erase(line.find("[60120001]"), 10);
        WR_GAE_FaultCode_Msg fault_code_msg_ = {};
        std::regex rgx(R"(is late by\s*([0-9.]+)\s*\[ms\])");
        std::smatch match;
        if (std::regex_search(line, match, rgx) && match.size() == 2) {
            double late_ms = std::stod(match[1].str());
            fault_code_msg_.level = 1;
            if (late_ms >= 0.0 && late_ms < 10.0) {
                fault_code_msg_.code = 60100206;
            } else if (late_ms >= 10.0 && late_ms < 60.0) {
                fault_code_msg_.code = 60100207;
            } else if (late_ms >= 60.0) {
                fault_code_msg_.code = 60100208;
            } else {
                return;
            }
            fault_code_pub->Write(fault_code_msg_);
        }
    } else if (line.find("[60120002]") != std::string::npos) {
        GAE_status_msg.state = WR_GAE_GAERobotStatus_WAIT_MOCAP;
    } else if (line.find("[60120003]") != std::string::npos) {
        GAE_status_msg.state = WR_GAE_GAERobotStatus_WAIT_HAND;
    } else if (line.find("[60120004]") != std::string::npos) {
        GAE_status_msg.state = WR_GAE_GAERobotStatus_RECEIVE_MOCAP;
    } else if (line.find("[60120005]") != std::string::npos) {
        GAE_status_msg.state = WR_GAE_GAERobotStatus_RECEIVE_HAND;
    } else if (line.find("[60120006]") != std::string::npos) {
        GAE_status_msg.state = WR_GAE_GAERobotStatus_DEBUG;
    } else if (line.find("[60120007]") != std::string::npos) {
        GAE_status_msg.state = WR_GAE_GAERobotStatus_MODEL_READY;
    } else if (line.find("[60120008]") != std::string::npos) {
        GAE_status_msg.state = WR_GAE_GAERobotStatus_ZERO_TORQUE;
    } else if (line.find("[60120009]") != std::string::npos) {
        GAE_status_msg.state = WR_GAE_GAERobotStatus_READY_POSE;
    } else if (line.find("[60120010]") != std::string::npos) {
        GAE_status_msg.state = WR_GAE_GAERobotStatus_MODEL_RUN;
    } else if (line.find("[60120012]") != std::string::npos) {
        GAE_status_msg.state = WR_GAE_GAERobotStatus_STOP;
    } else if (line.find("[60120013]") != std::string::npos) {
        GAE_status_msg.state = WR_GAE_GAERobotStatus_CROUNCH;
    }

    // ========== 4. 日志输出 ==========
    if (is_pub_log && log_GAE) { log_GAE->publisher(line, level); }
    std::cout << line << std::endl;
    line.clear();
}

void LogProcessWorker() {
    while (true) {
        LogQueueItem item;
        {
            std::unique_lock<std::mutex> lock(log_queue_mutex);
            log_queue_cv.wait(lock, [] { return !log_queue.empty(); });

            item = std::move(log_queue.front());
            log_queue.pop_front();
        }

        // 如果已经切换到新的子进程，旧进程残留日志直接丢弃，
        // 防止旧日志中的控制码误操作新进程。
        if (item.generation != process_generation.load(std::memory_order_relaxed)) {
            continue;
        }

        ProcessLogLine(item.line, item.generation);
    }
}

void StartProcess(char * name, WR_GAE_ModelSwitch_HAND hand) {
    if (is_running.load()) {
        DBG_INFO("[switch_model.StartProcess] is_running: " << is_running.load() << ", model_pid: " << model_pid);
        FRC_WARN("[switch_model.StartProcess] model is already running");
        log_GAE->publisher("model is already running", 2);
        return;
    }

    // 先切换 generation，再创建新进程。这样正在处理的旧日志也不会误操作新进程。
    const uint64_t generation = process_generation.fetch_add(1, std::memory_order_relaxed) + 1;
    dropped_log_count.store(0, std::memory_order_relaxed);
    ClearPendingLogLines();

    // 给config_name赋值
    std::string config_name = name;
    for (const auto& model : models) {
        std::cout << "model.publish_name: " << model.publish_name << ", config_name: " << model.config_name << std::endl;
        if (model.publish_name == name) {
            config_name = model.config_name;
            {
                GAE_status_msg.model_info.id = model.id;
                GAE_status_msg.model_info.name = strdup(model.publish_name.c_str());
                GAE_status_msg.model_info.version = strdup(model.version.c_str());
                GAE_status_msg.model_info.description = strdup(model.description.c_str());
                GAE_status_msg.model_info.bone_version = strdup(model.bone_version.c_str());
                GAE_status_msg.state = WR_GAE_GAERobotStatus_IDLE;
                if (hand == WR_GAE_ModelSwitch_NOFINGER) GAE_status_msg.hand_type = 0;
                else if (hand == WR_GAE_ModelSwitch_DEX3) GAE_status_msg.hand_type = 1;
                else if (hand == WR_GAE_ModelSwitch_WUJI) GAE_status_msg.hand_type = 2;
                else if (hand == WR_GAE_ModelSwitch_RESERVE1) GAE_status_msg.hand_type = 3;
                else if (hand == WR_GAE_ModelSwitch_RESERVE2) GAE_status_msg.hand_type = 4;
                else GAE_status_msg.hand_type = 0;
            }
            break;
        }
    }

    // ======== 从命令行参数读取 ========
    std::string mode        = g_result["mode"].as<std::string>();
    std::string device      = g_result["device"].as<std::string>();
    std::string net_iface   = g_result["net"].as<std::string>();
    std::string engine      = g_result["engine"].as<std::string>();
    std::string precision   = g_result["precision"].as<std::string>();
    std::string hands_type  = g_result["hands_type"].as<std::string>();
    std::string topic_name  = g_result["topic_name"].as<std::string>();
    std::string lang        = g_result["lang"].as<std::string>();

    // ======== 更新 BodyPose 中的手部配置 ========
    if (hand == WR_GAE_ModelSwitch_NOFINGER) hands_type = "box";
    else if (hand == WR_GAE_ModelSwitch_DEX3) hands_type = "dex3";
    else if (hand == WR_GAE_ModelSwitch_WUJI) hands_type = "wuji";
    else if (hand == WR_GAE_ModelSwitch_RESERVE1) hands_type = "inspire_dfx";
    else if (hand == WR_GAE_ModelSwitch_RESERVE2) hands_type = "brainco_revo2";
    cfg->hands_type = hands_type;
    body_pose->initHandStateSub();

    // ======== 拼接命令 ========
    std::vector<std::string> gae_args = {
        "-m", mode,
        "-c", config_name,
        "-d", device,
        "--net", net_iface,
        "--engine", engine,
        "--precision", precision,
        "--hands_type", hands_type,
        "--topic_name", topic_name,
        "--lang", lang,
    };

    if (g_result.count("version")) gae_args.push_back("--version");
    if (g_result.count("webctrl")) gae_args.push_back("--webctrl");
    if (g_result.count("no_default_pose")) gae_args.push_back("--no_default_pose");
    if (g_result.count("enable_zero_torque")) gae_args.push_back("--enable_zero_torque");
    if (g_result.count("gimbal")) gae_args.push_back("--gimbal");
    if (g_result.count("robotue")) gae_args.push_back("--robotue");

    std::string gae_args_str;
    for (const auto& arg : gae_args) {
        if (!gae_args_str.empty()) gae_args_str += " ";
        gae_args_str += arg;
    }
    FRC_INFO("[switch_model.StartProcess] gae_args_str: " << gae_args_str);
    log_GAE->publisher("gae_args_str: " + gae_args_str, 1);

    if (openpty(&pty_master_fd, &pty_slave_fd, nullptr, nullptr, nullptr) < 0) {
        perror("openpty");
        return;
    }

    model_pid = fork();
    if (model_pid < 0) {
        perror("fork");
        return;
    }

    if (model_pid == 0) {
        // 子进程创建新 session，脱离父进程控制终端
        setsid();

        // 让 pty slave 成为当前 session 的 controlling terminal
        ioctl(pty_slave_fd, TIOCSCTTY, 0);

        // 把 stdin / stdout / stderr 都重定向到 pty slave
        dup2(pty_slave_fd, STDIN_FILENO);
        dup2(pty_slave_fd, STDOUT_FILENO);
        dup2(pty_slave_fd, STDERR_FILENO);

        // 子进程不再需要 master/slave 原 fd
        close(pty_master_fd);
        close(pty_slave_fd);
        
#if USE_ORINDEC
        if (cfg->robot_name == "wlrobot_o1"){
            const char  *gae_enc_path = "/home/wlrobot/WLR_GAE/install/bin/G1.enc"; 
            std::vector<const char*> gae_argv;
            gae_argv.reserve(gae_args.size() + 2);
            gae_argv.push_back("g1");
            for (const auto& arg : gae_args) gae_argv.push_back(arg.c_str()); 
            gae_argv.push_back(nullptr);

            // set env 
            char         exe_path[1024];
            char         install_root[1024];
            char         buf[4096];
            /* 读取自身路径推导 install 根目录
            * orin_dec 在 install/bin/ 下 → install_root = install/ */
            {
                ssize_t len = readlink("/proc/self/exe", exe_path, sizeof(exe_path) - 1);
                if (len > 0) {
                    exe_path[len] = '\0';
                    /* 去掉 bin/orin_dec → install_root */
                    char *bin = strstr(exe_path, "/bin/");
                    if (bin) {
                        *bin = '\0';
                        snprintf(install_root, sizeof(install_root), "%s", exe_path);
                    }
                    else {
                        getcwd(install_root, sizeof(install_root));
                    }
                } else {
                    getcwd(install_root, sizeof(install_root));
                }
            }
            /* LD_LIBRARY_PATH: 绝对路径, memfd exec 也能正确解析 */
            snprintf(buf, sizeof(buf), "%s/lib", install_root);
            {
                char *cur_ld = getenv("LD_LIBRARY_PATH");
                if (cur_ld != NULL)
                {
                    size_t remain = sizeof(buf) - strlen(buf) - 1;
                    snprintf(buf + strlen(buf), remain, ":%s", cur_ld);
                }
            }
            setenv("LD_LIBRARY_PATH", buf, 1);
            printf("orin_dec: LD_LIBRARY_PATH = %s\n", buf);
            /* POLICY_DEPLOY_HOME: 绝对路径, g1 getPath() 用 */
            snprintf(buf, sizeof(buf), "%s/share/policy_deploy", install_root);
            setenv("POLICY_DEPLOY_HOME", buf, 1);
            printf("orin_dec: POLICY_DEPLOY_HOME = %s\n", buf);
            printf("orin_dec: starting decrypt flow\n");
            printf("  gae_enc_path = %s\n", gae_enc_path);

            int ret = 0;
            ret = orin_gae_dec(gae_enc_path, gae_argv.data());
            if (ret != 0) {
                fprintf(stderr, "orin_dec: orin_gae_dec failed (ret=%d)\n", ret);
                _exit(1);
            }

            int status = 0;
            pid_t child_pid = waitpid(-1, &status, 0);
            if (child_pid < 0) {
                perror("waitpid");
                _exit(1);
            }
            if (WIFEXITED(status))  _exit(WEXITSTATUS(status));
            if (WIFSIGNALED(status)) _exit(128 + WTERMSIG(status));
            _exit(1);
        } else 
#endif
        {
            std::string build_path = fs::canonical("/proc/self/exe").parent_path().string();
            std::string model_cmd = build_path + "/g1";
            for (const auto& arg : gae_args) {
                if (!model_cmd.empty()) model_cmd += " ";
                model_cmd += arg;
            }

            execl("/bin/bash", "bash", "-c", model_cmd.c_str(), nullptr);
            perror("execl failed");
            _exit(1);
        }
    }

    close(pty_slave_fd);
    pty_slave_fd = -1;

    is_running.store(true);
    FRC_INFO("[switch_model.StartProcess] model started as background daemon (PID = " << model_pid << ")");
    log_GAE->publisher("model started as background daemon (PID = " + std::to_string(model_pid) + ")", 1);

    // Reader thread：只做 read + 拆行 + 入有界队列，不执行 ProcessLogLine。
    const int reader_fd = pty_master_fd;
    std::thread log_reader_thread([reader_fd, generation]() {
        char buffer[512];
        std::string line;

        while (is_running.load() && generation == process_generation.load(std::memory_order_relaxed)) {
            ssize_t n = read(reader_fd, buffer, sizeof(buffer));
            if (n <= 0) break;

            for (ssize_t i = 0; i < n; ++i) {
                if (buffer[i] == '\n') {
                    EnqueueLogLine(generation, std::move(line));
                    line.clear();
                } else {
                    line.push_back(buffer[i]);
                }
            }
        }

        // 子进程最后一行没有换行符时，也送去处理。
        if (!line.empty() &&
            generation == process_generation.load(std::memory_order_relaxed)) {
            EnqueueLogLine(generation, std::move(line));
        }

        // 只有当前 reader 仍属于当前进程时才修改运行状态，
        // 避免旧 reader 退出时把新启动的进程误标记为 stopped。
        if (generation == process_generation.load(std::memory_order_relaxed)) {
            is_running.store(false);
            if (GAE_status_msg.state != WR_GAE_GAERobotStatus_MODEL_ERROR) GAE_status_msg.state = WR_GAE_GAERobotStatus_STOP;
        }

        if (generation == process_generation.load(std::memory_order_relaxed)) {
            const uint64_t dropped = dropped_log_count.load(std::memory_order_relaxed);
            if (dropped > 0) {
                FRC_WARN("[switch_model.StartProcess] log queue overflow, dropped oldest log lines: " << dropped);
            }
        }
        FRC_INFO("[switch_model.StartProcess] Log reader thread exited");
    });
    log_reader_thread.detach();
}

void StopProcess() {
    FRC_INFO("[switch_model.StopProcess] Stopping model process");
    if (!is_running.load() || model_pid < 0) {
        if (!is_running.load()) FRC_WARN("[switch_model.StopProcess] predefine:model_not_running");
        if (model_pid < 0) FRC_WARN("[switch_model.StopProcess] predefine:model_pid_invalid");
        return;
    }

    kill(-model_pid, SIGKILL);
    int status;
    waitpid(model_pid, &status, 0);
    if (pty_master_fd >= 0) {
        close(pty_master_fd);
        pty_master_fd = -1;
    }
    FRC_INFO("[switch_model.StopProcess] model process stopped");
    log_GAE->publisher("model process stopped", 1);

    is_running.store(false);
    model_pid = -1;

    // 使已经入队但尚未处理的旧日志失效，并立即释放队列空间。
    process_generation.fetch_add(1, std::memory_order_relaxed);
    ClearPendingLogLines();

    GAE_status_msg.state = WR_GAE_GAERobotStatus_ESTOP;
}

void ModelHandler(const WR_GAE_ModelSwitch_Msg& msg) {
    FRC_INFO("[switch_model.ModelHandler] ModelSwitch signal received. modelid = " << msg.id << ", modelname = " << msg.name 
        << ", cmds = " << msg.cmds << ", hand = " << msg.hand << ", timestamp = " << msg.timestamp);
    log_GAE->publisher("ModelSwitch signal received. modelid = " + std::to_string(msg.id) + ", modelname = " + msg.name 
        + ", cmds = " + std::to_string(msg.cmds) + ", hand = " + std::to_string(msg.hand) + ", timestamp = " + std::to_string(msg.timestamp), 1);

    WR_GAE_ModelSwitch_Msg model_response_msg_;
    model_response_msg_.id   = msg.id;
    model_response_msg_.name = msg.name;
    model_response_msg_.cmds = msg.cmds;
    model_response_msg_.hand = msg.hand;
    model_response_msg_.timestamp = static_cast<int32_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count());

    if (msg.cmds == WR_GAE_ModelSwitch_LOAD_MODEL) StartProcess(model_response_msg_.name, model_response_msg_.hand);
    if (msg.cmds == WR_GAE_ModelSwitch_KILL_MODEL) StopProcess();
}

void ModelListUpdate() {
    const std::string config_dir = getPath("config/publish/");

    std::int32_t id_counter = 0;
    models.clear(); // 每次接收到请求时清空旧数据，重新加载

    // 遍历 config 目录
    for (const auto& entry : fs::directory_iterator(config_dir)) {
        if (!entry.is_regular_file()) continue;
        const std::string path = entry.path().string();
        if (entry.path().extension() != ".yaml" && entry.path().extension() != ".yml") continue;

        try {
            YAML::Node yaml = YAML::LoadFile(path);
            if (!yaml["robot_name"] || yaml["robot_name"].as<std::string>() != cfg->robot_name) continue; // 判断robot_name
            if (!yaml["is_published"] || !yaml["is_published"].as<bool>()) continue; // 判断 is_published

            // 读取字段
            ModelTmp tmp;
            tmp.id = id_counter++;
            tmp.publish_name = yaml["publish_name"] ? yaml["publish_name"].as<std::string>() : "";
            tmp.config_name = "publish/" + entry.path().stem().string();
            tmp.version = yaml["publish_version"] ? yaml["publish_version"].as<std::string>() : "";
            tmp.description = yaml["publish_description"] ? yaml["publish_description"].as<std::string>() : "";
            tmp.bone_version = yaml["bone_version"] ? yaml["bone_version"].as<std::string>() : "";

            models.push_back(tmp);

        } catch (const std::exception& e) {
            std::cerr << "Failed to load YAML: " << path << ", error: " << e.what() << std::endl;
        }
    }

    FRC_INFO("[switch_model.ModelListUpdate] Model list updated.");
    log_GAE->publisher("Model list updated.", 1);

    // // 打印models
    // std::cout << "Loaded models:" << std::endl;
    // for (const auto& model : models) {
    //     std::cout << "id: " << model.id
    //               << ", publish_name: " << model.publish_name
    //               << ", config_name: " << model.config_name
    //               << ", version: " << model.version
    //               << ", description: " << model.description << std::endl;
    // }
}

void ModelListHandler(const WR_GAE_ModelList_Msg& info) {
    FRC_INFO("[switch_model.ModelListHandler] Model list request received.");
    log_GAE->publisher("Model list request received.", 1);
    // 更新模型列表
    ModelListUpdate();

    // 分配 DDS 消息
    uint32_t model_count = models.size();

    WR_GAE_ModelList_Msg *msg = WR_GAE_ModelList_Msg__alloc();
    msg->model._length = model_count;
    msg->model._maximum = model_count;
    msg->model._release = true;
    msg->model._buffer = dds_sequence_WR_GAE_ModelList_Model_allocbuf(model_count);

    // 填充数据（id 按顺序）
    for (uint32_t i = 0; i < model_count; ++i) {
        msg->model._buffer[i].id = models[i].id;  // 顺序编号
        msg->model._buffer[i].name = strdup(models[i].publish_name.c_str());
        msg->model._buffer[i].version = strdup(models[i].version.c_str());
        msg->model._buffer[i].description = strdup(models[i].description.c_str());
#if USE_CLOSEDLOOP
        msg->model._buffer[i].bone_version = strdup(models[i].bone_version.c_str());
#endif
    }

    // 发送
    model_list_response_pub->Write(*msg);
    FRC_INFO("[switch_model.ModelListHandler] Model list sent successfully.");
    log_GAE->publisher("Model list sent successfully.", 1);

    // 释放
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    for (uint32_t i = 0; i < model_count; ++i) {
        free(msg->model._buffer[i].name);
        free(msg->model._buffer[i].version);
        free(msg->model._buffer[i].description);
#if USE_CLOSEDLOOP
        free(msg->model._buffer[i].bone_version);
#endif
    }
    free(msg->model._buffer);
    free(msg);
}

int main(int argc, char** argv) {
    cxxopts::Options options("switch_model", "model switch");
    tools::addCommonRobotOptions(options);

    options.add_options("program")
      ("m,mode", "Mode: sim2mujoco or sim2real", cxxopts::value<std::string>())
      ("headless", "Run in headless mode (no GUI)", cxxopts::value<bool>()->default_value("false"))
      ("d,device", "Device to use: cpu or cuda", cxxopts::value<std::string>()->default_value("cuda"))
      ("engine", "Inference engine type: libtorch | tensorrt", cxxopts::value<std::string>()->default_value("tensorrt"))
      ("precision", "Inference precision: fp32 | fp16 | int8", cxxopts::value<std::string>()->default_value("fp32"))
      ("no_default_pose", "disable move to default pose", cxxopts::value<bool>()->default_value("false"))
      ("enable_zero_torque", "enable zero torque", cxxopts::value<bool>()->default_value("false"))
      ("interface2in", "Interface of cyclonedds to in", cxxopts::value<std::string>())
      ("interface2out", "Interface of cyclonedds to out", cxxopts::value<std::string>())
      ("log", "Enable robot data logging", cxxopts::value<bool>()->default_value("false"))
      ("log_name", "Suffix for the log folder (e.g., run1 -> time_run1)", cxxopts::value<std::string>()->default_value(""))
      ("gimbal", "Enable head gimbal", cxxopts::value<bool>()->default_value("false"))
      ("robotue", "Enable robot ue control", cxxopts::value<bool>()->default_value("false"));

      g_result = options.parse(argc, argv);
   
    if (!g_result.count("mode") || !g_result.count("config")) {
      FRC_INFO("[Main] \n" << options.help());
      return 0;
    }

    ProgramOptions opts;
    if(!tools::getCommonOpts(opts, g_result)) return -1;
    std::string config_name = g_result["config"].as<std::string>();
    cfg = tools::loadConfig(config_name);
    tools::adjustConfigByOpts(cfg, opts);

    if (!update_cyclone_interface()) {
        FRC_ERROR("[switch_model.mian] Failed to update CycloneDDS interface, cannot start program");
        return -1;
    } 

    log_GAE = std::make_shared<LogGAE>(cfg);
    status_GAE = std::make_shared<GAERobotStatus>(cfg, GAE_status_msg);

    body_pose = std::make_shared<BodyPose>(cfg);
    body_pose->startPubBodyPose();

    ModelListUpdate();

    std::thread(LogProcessWorker).detach(); // 独立日志处理线程：ProcessLogLine 再慢也不会阻塞 PTY read。

    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id); 
    fault_code_pub = std::make_unique<custom::ChannelPublisher<WR_GAE_FaultCode_Msg>>(cfg->fault_code_topic, &WR_GAE_FaultCode_Msg_desc);
    fault_code_pub->InitChannel();
    
    inference_pub = std::make_unique<custom::ChannelPublisher<WR_GAE_Inference_Msg>>(cfg->inference_topic, &WR_GAE_Inference_Msg_desc);
    inference_pub->InitChannel();
    
    web_cmds_response_pub = std::make_unique<custom::ChannelPublisher<WR_GAE_WebCmds_Msg>>(cfg->web_cmds_response_topic, &WR_GAE_WebCmds_Msg_desc);
    web_cmds_response_pub->InitChannel();
    
    model_list_response_pub = std::make_unique<custom::ChannelPublisher<WR_GAE_ModelList_Msg>>(cfg->model_list_response_topic, &WR_GAE_ModelList_Msg_desc);
    model_list_response_pub->InitChannel();

    model_switch_sub = std::make_unique<custom::ChannelSubscriber<WR_GAE_ModelSwitch_Msg>>(cfg->model_switch_topic, &WR_GAE_ModelSwitch_Msg_desc, ModelHandler);
    model_switch_sub->InitChannel(); 

    model_list_sub = std::make_unique<custom::ChannelSubscriber<WR_GAE_ModelList_Msg>>(cfg->model_list_topic, &WR_GAE_ModelList_Msg_desc, ModelListHandler);
    model_list_sub->InitChannel(); 

    FRC_INFO("[switch_model.main] Program switch_model started.");
    log_GAE->publisher("Program switch_model started.", 1);

    while (true) { std::this_thread::sleep_for(std::chrono::seconds(1)); }
    return 0;
}
