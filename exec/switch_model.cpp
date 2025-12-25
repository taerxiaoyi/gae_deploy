#include <iostream>
#include <fstream>
#include <sstream>
#include <filesystem>
#include <regex>
#include <cstdio>
#include <cstdlib>
#include <unistd.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <thread>
#include <chrono>

#include "config/BaseRobotConfig.h"
#include "utility/cxxopts.hpp"
#include "utility/real/log_GAE.h"
#include "tasks/utils/mocap/ModelSwitchMsg.h"
#include "tasks/utils/mocap/InfInfoMsg.h"
#include "tasks/utils/mocap/WebCmdsMsg.h"
#include "tasks/utils/mocap/SpecCmdsMsg.h"
#include "tasks/utils/mocap/FaultCodeInfoMsg.h"
#include "utility/tools.h"

#include "custom/robot/channel/channel_publisher.hpp"
#include "custom/robot/channel/channel_subscriber.hpp"
namespace custom = alan::robot::channel;
namespace fs = std::filesystem;

cxxopts::ParseResult g_result;
std::shared_ptr<BaseRobotConfig> cfg = nullptr;
std::shared_ptr<LogGAE> logGAE = nullptr;

std::unique_ptr<custom::ChannelSubscriber<WR_GAE_ModelSwitch_Msg>> web_command_subscriber_;
std::unique_ptr<custom::ChannelPublisher<WR_GAE_ModelSwitch_Msg>> model_response_publisher_; 
std::unique_ptr<custom::ChannelPublisher<WR_GAE_FaultCodeInfoMsg>> fault_code_publisher_; 
std::unique_ptr<custom::ChannelPublisher<WR_GAE_SpecCmdsMsg>> spec_cmds_publisher_; 
std::unique_ptr<custom::ChannelPublisher<WR_GAE_WebCmds_Msg>> web_cmds_publisher_; 
std::unique_ptr<custom::ChannelPublisher<WR_GAE_InfInfo_Msg>> inf_info_publisher_; 

bool isRunning = false;
pid_t g1_pid = -1;
int pipe_fd[2]; // pipe for parent process to read child logs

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
    // ---------- 1. Auto detect Wi-Fi interface ----------
    auto get_wifi_iface = []() -> std::string {
        std::string iface = exec_cmd(
            "nmcli -t -f DEVICE,TYPE,STATE dev | grep ':wifi:connected' | cut -d: -f1");
        iface.erase(std::remove(iface.begin(), iface.end(), '\n'), iface.end());
        return iface;
    };

    std::string iface;
    while (true) {
        iface = get_wifi_iface();
        if (iface.empty()) {
            FRC_ERROR("[switch_model.update_cyclone_interface] Wi-Fi interface not found, retrying in 2 seconds...");
            std::this_thread::sleep_for(std::chrono::seconds(2));
        } else {
            FRC_INFO("[switch_model.update_cyclone_interface] Detected Wi-Fi interface: " << iface);
            break;
        }
    }

    // ---------- 2. Resolve program path ----------
    fs::path exec_path;
    try {
        exec_path = fs::canonical("/proc/self/exe");
    } catch (const std::exception &e) {
        FRC_ERROR("[switch_model.update_cyclone_interface] Failed to get program path: " << e.what());
        return false;
    }

    fs::path script_dir = exec_path.parent_path();
    std::string cyclone_file = (script_dir / "../etc/cyclonedds.xml").string();

    // ---------- 3. Open and update CycloneDDS XML ----------
    std::ifstream in(cyclone_file);
    if (!in.is_open()) {
        FRC_ERROR("[switch_model.update_cyclone_interface] Unable to open CycloneDDS file: " << cyclone_file);
        return false;
    }

    std::stringstream buffer;
    buffer << in.rdbuf();
    std::string content = buffer.str();
    in.close();

    std::string updated = std::regex_replace(
        content,
        std::regex(R"(name=\"[^\"]*\")"),
        "name=\"" + iface + "\""
    );

    std::ofstream out(cyclone_file);
    if (!out.is_open()) {
        FRC_ERROR("[switch_model.update_cyclone_interface] Unable to write CycloneDDS file");
        return false;
    }

    out << updated;
    out.close();

    // ---------- 4. Set environment variable ----------
    setenv("CYCLONEDDS_URI", cyclone_file.c_str(), 1);

    FRC_INFO("[switch_model.update_cyclone_interface] CycloneDDS interface updated to: " << iface);
    FRC_INFO("[switch_model.update_cyclone_interface] CYCLONEDDS_URI = " << cyclone_file);

    return true;
}

void ProcessLogLine(std::string& line) {
    // ========== 1. 计算日志级别 ==========
    int level = 1;
    if (line.find("HIGHLIGHT") != std::string::npos) level = 4;
    else if (line.find("ERROR") != std::string::npos) {
        level = 3;
        // std::regex code_regex(R"(0x6000[0-9A-Fa-f]{2})");
        // std::smatch match;
        // if (std::regex_search(line, match, code_regex)) {
        //     uint32_t code = std::stoul(match.str(), nullptr, 16);
        //     WR_GAE_FaultCodeInfoMsg fault_code_msg_;
        //     fault_code_msg_.warnlevel = "FAULT";
        //     fault_code_msg_.code = code;
        //     fault_code_publisher_->Write(fault_code_msg_);
        // }
    }
    else if (line.find("WARN") != std::string::npos) {
        level = 2;
        // std::regex code_regex(R"(0x6000[0-9A-Fa-f]{2})");
        // std::smatch match;
        // if (std::regex_search(line, match, code_regex)) {
        //     uint32_t code = std::stoul(match.str(), nullptr, 16);
        //     WR_GAE_FaultCodeInfoMsg fault_code_msg_;
        //     fault_code_msg_.warnlevel = "WARNING";
        //     fault_code_msg_.code = code;
        //     fault_code_publisher_->Write(fault_code_msg_);
        // }
    }
    else if (line.find("INFO") != std::string::npos) level = 1;

    // ========== 2. 业务消息解析 ==========
    const auto now_ts = static_cast<int32_t>(std::chrono::system_clock::to_time_t(
            std::chrono::system_clock::now()));
    if (line.find("[0x610010]") != std::string::npos) {
        WR_GAE_InfInfo_Msg inf_info_msg;
        line.erase(line.find("[0x610010]"), 10);
        std::regex rgx(
            R"(AVG:\s*([0-9.]+)\s*ms\s*\|\s*STDDEV:\s*([0-9.]+)\s*ms)");
        std::smatch match;
        if (std::regex_search(line, match, rgx) && match.size() == 3) {
            inf_info_msg.latency = std::stod(match[1].str());
            inf_info_msg.stddev  = std::stod(match[2].str());
        }
        inf_info_msg.timestamp = now_ts;
        inf_info_publisher_->Write(inf_info_msg);
    } else if (line.find("[0x610000]") != std::string::npos) {
        WR_GAE_WebCmds_Msg msg;
        line.erase(line.find("[0x610000]"), 10);
        msg.cmds = WR_GAE_WebCmds_READY_POSE;
        msg.timestamp = now_ts;
        web_cmds_publisher_->Write(msg);
    } else if (line.find("[0x610001]") != std::string::npos) {
        WR_GAE_WebCmds_Msg msg;
        line.erase(line.find("[0x610001]"), 10);
        msg.cmds = WR_GAE_WebCmds_FOLLOW_START;
        msg.timestamp = now_ts;
        web_cmds_publisher_->Write(msg);
    } else if (line.find("[0x610002]") != std::string::npos) {
        WR_GAE_WebCmds_Msg msg;
        line.erase(line.find("[0x610002]"), 10);
        msg.cmds = WR_GAE_WebCmds_HOLD_POSITION;
        msg.timestamp = now_ts;
        web_cmds_publisher_->Write(msg);
    } else if (line.find("[0x610003]") != std::string::npos) {
        WR_GAE_WebCmds_Msg msg;
        line.erase(line.find("[0x610003]"), 10);
        msg.cmds = WR_GAE_WebCmds_RELEASE_POSITION;
        msg.timestamp = now_ts;
        web_cmds_publisher_->Write(msg);
    } else if (line.find("[0x610004]") != std::string::npos) {
        WR_GAE_WebCmds_Msg msg;
        line.erase(line.find("[0x610004]"), 10);
        msg.cmds = WR_GAE_WebCmds_KILL_PROGRAM;
        msg.timestamp = now_ts;
        web_cmds_publisher_->Write(msg);
    } else if (line.find("[0x610005]") != std::string::npos) {
        WR_GAE_SpecCmdsMsg msg;
        line.erase(line.find("[0x610005]"), 10);
        msg.cmds = WR_GAE_EStop;
        msg.timestamp = now_ts;
        spec_cmds_publisher_->Write(msg);
    }

    // ========== 3. 日志输出 ==========
    logGAE->publisher(line, level);
    std::cout << line << std::endl;
    line.clear();
}

void StartProcess() {
    if (isRunning) return;

    if (!update_cyclone_interface()) {
        FRC_ERROR("[switch_model.StartProcess] Failed to update CycloneDDS interface, cannot start g1");
        logGAE->publisher("[switch_model.StartProcess] Failed to update CycloneDDS interface, cannot start g1", 3);
        return;
    }

    fs::path exec_path = fs::canonical("/proc/self/exe");
    fs::path script_dir = exec_path.parent_path();
    std::string build_path = script_dir.string();
    std::string cyclone_file = (script_dir / "../etc/cyclonedds.xml").string();

    // ======== 从命令行参数读取 ========
    std::string mode        = g_result["mode"].as<std::string>();
    std::string config_name = g_result["config"].as<std::string>();
    std::string device      = g_result["device"].as<std::string>();
    std::string net_iface   = g_result["net"].as<std::string>();
    std::string engine      = g_result["engine"].as<std::string>();
    std::string precision   = g_result["precision"].as<std::string>();
    std::string hands_type  = g_result["hands_type"].as<std::string>();
    std::string topic_name  = g_result["topic_name"].as<std::string>();
    std::string lang        = g_result["lang"].as<std::string>();

    // ======== 拼接命令 ========
    std::string g1_cmd =
        "export CYCLONEDDS_URI=" + cyclone_file + " ; " +
        build_path + "/g1"
        " -m " + mode +
        " -c " + config_name +
        " -d " + device +
        " --net " + net_iface +
        " --engine " + engine +
        " --precision " + precision +
        " --hands_type " + hands_type +
        " --topic_name " + topic_name +
        " --lang " + lang;

    if (g_result.count("version")) {
        g1_cmd += " --version";
    }

    if (pipe(pipe_fd) < 0) {
        perror("pipe");
        return;
    }

    g1_pid = fork();
    if (g1_pid < 0) {
        perror("fork");
        return;
    }

    if (g1_pid == 0) {
        setsid();
        close(pipe_fd[0]);

        dup2(pipe_fd[1], STDOUT_FILENO);
        dup2(pipe_fd[1], STDERR_FILENO);
        close(pipe_fd[1]);

        execl("/bin/bash", "bash", "-c", g1_cmd.c_str(), nullptr);
        perror("execl failed");
        exit(1);
    }

    close(pipe_fd[1]);
    isRunning = true;
    FRC_INFO("[switch_model.StartProcess] g1 started as background daemon (PID = " << g1_pid << ")");
    logGAE->publisher("[switch_model.StartProcess] g1 started as background daemon (PID = " + std::to_string(g1_pid) + ")", 1);

    std::thread log_thread([]() {
        char buffer[512];
        std::string line;
        while (isRunning) {
            ssize_t n = read(pipe_fd[0], buffer, sizeof(buffer));
            if (n <= 0) break;
            for (ssize_t i = 0; i < n; i++) {
                if (buffer[i] == '\n') {
                    ProcessLogLine(line);
                } else {
                    line.push_back(buffer[i]);
                }
            }
        }
        isRunning = false;
        FRC_INFO("[switch_model.StartProcess] Log thread exited, isRunning reset to false");
    });
    log_thread.detach();
}

void StopProcess() {
    FRC_INFO("[switch_model.StopProcess] Stopping g1 process");
    if (!isRunning || g1_pid < 0) {
        if (!isRunning) FRC_WARN("[switch_model.StopProcess] g1 process not running");
        if (g1_pid < 0) FRC_WARN("[switch_model.StopProcess] g1 PID invalid, no process found");
        return;
    }

    kill(-g1_pid, SIGKILL);
    int status;
    waitpid(g1_pid, &status, 0);
    close(pipe_fd[0]);
    FRC_INFO("[switch_model.StopProcess] g1 process stopped");

    isRunning = false;
    g1_pid = -1;
}

void ModelHandler(const WR_GAE_ModelSwitch_Msg& msg) {
    std::cout << "===============================================" << std::endl;
    std::cout << "cmds: " << msg.cmds << std::endl;
    std::cout << "timestamp: " << msg.timestamp << std::endl;
    std::cout << "===============================================" << std::endl;
    logGAE->publisher("收到ModelSwitch信号，msg.cmds ： " + msg.cmds, 1);

    WR_GAE_ModelSwitch_Msg model_response_msg_;
    model_response_msg_.cmds = msg.cmds;
    model_response_msg_.timestamp = static_cast<int32_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count());
    model_response_publisher_->Write(model_response_msg_); 

    if (msg.cmds == WR_GAE_ModelSwitch_LOAD_MODEL && !isRunning) StartProcess();
    if (msg.cmds == WR_GAE_ModelSwitch_KILL_MODEL) StopProcess();
}

int main(int argc, char** argv) {
    cxxopts::Options options("switch_model", "model switch");
    options.add_options()
      ("m,mode", "Mode: sim2mujoco or sim2real", cxxopts::value<std::string>()->default_value("sim2real"))
      ("c,config", "Config name: g1_eman", cxxopts::value<std::string>()->default_value("g1_eman"))
      ("headless", "Run in headless mode (no GUI)", cxxopts::value<bool>()->default_value("false"))
      ("d,device", "Device to use: cpu or cuda", cxxopts::value<std::string>()->default_value("cpu"))
      ("n,net", "Network interface name for sim2real", cxxopts::value<std::string>()->default_value("eth0"))
      ("engine", "Inference engine type: libtorch | tensorrt", cxxopts::value<std::string>()->default_value("libtorch"))
      ("precision", "Inference precision: fp32 | fp16 | int8", cxxopts::value<std::string>()->default_value("fp32"))
      ("hands_type", "hands_type type: box | dex3", cxxopts::value<std::string>()->default_value("box"))
      ("topic_name", "Topic prefix: mujoco | rt", cxxopts::value<std::string>()->default_value("mujoco"))
      ("l,lang", "Language: en | zh", cxxopts::value<std::string>()->default_value("en"))
      ("v,version", "Show version information")
      ("h,help", "Show help");

    g_result = options.parse(argc, argv);

    std::string config_name = g_result["config"].as<std::string>();
    cfg = tools::loadConfig(config_name);

    if (!update_cyclone_interface()) {
        FRC_ERROR("[switch_model.main] Failed to update CycloneDDS interface, cannot start g1");
        return -1;
    }

    logGAE = std::make_shared<LogGAE>();
    logGAE->publisher("Program switch_model started.", 1);
    FRC_INFO("[switch_model.main] Program switch_model started ...");
    
    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id); 
    fault_code_publisher_ = std::make_unique<custom::ChannelPublisher<WR_GAE_FaultCodeInfoMsg>>(
        "WR/FaultCodeInfo", 
        &WR_GAE_FaultCodeInfoMsg_desc
    );
    fault_code_publisher_->InitChannel();
    
    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id); 
    inf_info_publisher_ = std::make_unique<custom::ChannelPublisher<WR_GAE_InfInfo_Msg>>(
        "WR/InfInfo", 
        &WR_GAE_InfInfo_Msg_desc
    );
    inf_info_publisher_->InitChannel();
    
    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id); 
    model_response_publisher_ = std::make_unique<custom::ChannelPublisher<WR_GAE_ModelSwitch_Msg>>(
        "WR/ModelResponse", 
        &WR_GAE_ModelSwitch_Msg_desc
    );
    model_response_publisher_->InitChannel();
    
    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id); 
    spec_cmds_publisher_ = std::make_unique<custom::ChannelPublisher<WR_GAE_SpecCmdsMsg>>(
        "WR/SpecCmdsResponse", 
        &WR_GAE_SpecCmdsMsg_desc
    );
    spec_cmds_publisher_->InitChannel();
    
    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id); 
    web_cmds_publisher_ = std::make_unique<custom::ChannelPublisher<WR_GAE_WebCmds_Msg>>(
        "WR/CmdsResponse", 
        &WR_GAE_WebCmds_Msg_desc
    );
    web_cmds_publisher_->InitChannel();

    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id);
    web_command_subscriber_ = std::make_unique<custom::ChannelSubscriber<WR_GAE_ModelSwitch_Msg>>(
        "WR/ModelSwitch", 
        &WR_GAE_ModelSwitch_Msg_desc,
        ModelHandler
    );
    web_command_subscriber_->InitChannel(); 

    while (true) {
        std::this_thread::sleep_for(std::chrono::seconds(1));
    }

    return 0;
}
