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
#include "utility/tools.h"

#include "client/log_GAE.h"
#include "client/msg/FaultCodeMsg.h"
#include "client/msg/InferenceMsg.h"
#include "client/msg/LogGAEMsg.h"
#include "client/msg/ModelSwitchMsg.h"
#include "client/msg/SpecCmdsMsg.h"
#include "client/msg/WebCmdsMsg.h"

#include "custom/robot/channel/channel_publisher.hpp"
#include "custom/robot/channel/channel_subscriber.hpp"
namespace custom = alan::robot::channel;
namespace fs = std::filesystem;

cxxopts::ParseResult g_result;
std::shared_ptr<BaseRobotConfig> cfg = nullptr;
std::shared_ptr<LogGAE> logGAE = nullptr;

std::unique_ptr<custom::ChannelSubscriber<WR_GAE_ModelSwitch_Msg>> web_command_subscriber_;
std::unique_ptr<custom::ChannelPublisher<WR_GAE_ModelSwitch_Msg>> model_response_publisher_; 
std::unique_ptr<custom::ChannelPublisher<WR_GAE_FaultCode_Msg>> fault_code_publisher_; 
std::unique_ptr<custom::ChannelPublisher<WR_GAE_SpecCmds_Msg>> spec_cmds_publisher_; 
std::unique_ptr<custom::ChannelPublisher<WR_GAE_WebCmds_Msg>> web_cmds_publisher_; 
std::unique_ptr<custom::ChannelPublisher<WR_GAE_Inference_Msg>> inference_publisher_; 

bool isRunning = false;
pid_t model_pid = -1;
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
            "nmcli -t -f DEVICE,TYPE,STATE dev | grep ':ethernet:connected' | cut -d: -f1");
            // "nmcli -t -f DEVICE,TYPE,STATE dev | grep ':wifi:connected' | cut -d: -f1");
        iface.erase(std::remove(iface.begin(), iface.end(), '\n'), iface.end());
        return iface;
    };

    std::string iface;
    while (true) {
        iface = get_wifi_iface();
        if (iface.empty()) {
            FRC_ERROR("[switch_model.update_cyclone_interface] predefine:wifi_interface_not_found");
            if (logGAE) logGAE->publisher("[0x600010] Wi-Fi interface not found, retrying in 2 seconds...", 3);
            std::this_thread::sleep_for(std::chrono::seconds(2));
        } else {
            FRC_INFO("[switch_model.update_cyclone_interface] Detected Ethernet interface: " << iface);
            break;
        }
    }

    // ---------- 2. Resolve program path ----------
    fs::path exec_path;
    try {
        exec_path = fs::canonical("/proc/self/exe");
    } catch (const std::exception &e) {
        FRC_ERROR("[switch_model.update_cyclone_interface] predefine:failed_get_program_path" << e.what());
        if (logGAE) logGAE->publisher("[0x600100] Failed to get program path: " + std::string(e.what()), 3);
        return false;
    }

    fs::path script_dir = exec_path.parent_path();
    std::string cyclone_file = (script_dir / "../etc/cyclonedds.xml").string();

    // ---------- 3. Open and update CycloneDDS XML ----------
    std::ifstream in(cyclone_file);
    if (!in.is_open()) {
        FRC_ERROR("[switch_model.update_cyclone_interface] predefine:unable_open_CycloneDDS_file" << cyclone_file);
        if (logGAE) logGAE->publisher("[0x600101] Unable to open CycloneDDS file: " + std::string(cyclone_file), 3);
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
        FRC_ERROR("[switch_model.update_cyclone_interface] predefine:unable_write_CycloneDDS_file" << cyclone_file);
        if (logGAE) logGAE->publisher("[0x600102] Unable to write CycloneDDS file: " + std::string(cyclone_file), 3);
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
    if (line.find("[0x600032]") != std::string::npos || line.find("[0x600033]") != std::string::npos || line.find("[0x600035]") != std::string::npos) {
        kill(-model_pid, SIGKILL);
        int status;
        waitpid(model_pid, &status, 0);
        close(pipe_fd[0]);

        isRunning = false;
        model_pid = -1;
    }

    // ========== 1. 计算日志级别 ==========
    int level = 1;
    if (line.find("[HIGHLIGHT") != std::string::npos) level = 4;
    else if (line.find("[CRITICAL") != std::string::npos) { level = 3;
        std::regex code_regex(R"(\[(0x600[0-9A-Fa-f]{3})\]\s?)");
        std::smatch match;
        if (std::regex_search(line, match, code_regex)) {
            uint32_t code = std::stoul(match[1].str(), nullptr, 16);
            WR_GAE_FaultCode_Msg fault_code_msg_ = {};
            fault_code_msg_.warnlevel = const_cast<char*>("FAULT");
            fault_code_msg_.code = code;
            fault_code_publisher_->Write(fault_code_msg_);
        }
        line = std::regex_replace(line, code_regex, "");
    }
    else if (line.find("[ERROR") != std::string::npos) { level = 3;
        std::regex code_regex(R"(\[(0x600[0-9A-Fa-f]{3})\]\s?)");
        std::smatch match;
        if (std::regex_search(line, match, code_regex)) {
            uint32_t code = std::stoul(match[1].str(), nullptr, 16);
            WR_GAE_FaultCode_Msg fault_code_msg_ = {};
            fault_code_msg_.warnlevel = const_cast<char*>("FAULT");
            fault_code_msg_.code = code;
            fault_code_publisher_->Write(fault_code_msg_);
        }
        line = std::regex_replace(line, code_regex, "");
    }
    else if (line.find("[WARN") != std::string::npos) { level = 2;
        std::regex code_regex(R"(\[(0x600[0-9A-Fa-f]{3})\]\s?)");
        std::smatch match;
        if (std::regex_search(line, match, code_regex)) {
            uint32_t code = std::stoul(match[1].str(), nullptr, 16);
            WR_GAE_FaultCode_Msg fault_code_msg_ = {};
            fault_code_msg_.warnlevel = const_cast<char*>("WARNING");
            fault_code_msg_.code = code;
            fault_code_publisher_->Write(fault_code_msg_);
        }
        line = std::regex_replace(line, code_regex, "");
    }
    else if (line.find("[INFO") != std::string::npos) level = 1;

    // ========== 2. 业务消息解析 ==========
    const auto now_ts = static_cast<int32_t>(std::chrono::system_clock::to_time_t(
            std::chrono::system_clock::now()));
    if (line.find("[0x610010]") != std::string::npos) {
        WR_GAE_Inference_Msg inference_msg;
        line.erase(line.find("[0x610010]"), 10);
        std::regex rgx(
            R"(AVG:\s*([0-9.]+)\s*ms\s*\|\s*STDDEV:\s*([0-9.]+)\s*ms)");
        std::smatch match;
        if (std::regex_search(line, match, rgx) && match.size() == 3) {
            inference_msg.latency = std::stod(match[1].str());
            inference_msg.stddev  = std::stod(match[2].str());
        }
        inference_msg.timestamp = now_ts;
        inference_publisher_->Write(inference_msg);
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
        WR_GAE_SpecCmds_Msg msg;
        line.erase(line.find("[0x610005]"), 10);
        msg.cmds = WR_GAE_SpecCmds_EStop;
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
        FRC_ERROR("[switch_model.StartProcess] Failed to update CycloneDDS interface, cannot start model");
        logGAE->publisher("Failed to update CycloneDDS interface, cannot start model", 3);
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
    bool enable_webctrl     = g_result["webctrl"].as<bool>();

    // ======== 拼接命令 ========
    std::string model_cmd =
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
        model_cmd += " --version";
    }

    if (g_result.count("webctrl")) {
        model_cmd += " --webctrl";
    }

    if (pipe(pipe_fd) < 0) {
        perror("pipe");
        return;
    }

    model_pid = fork();
    if (model_pid < 0) {
        perror("fork");
        return;
    }

    if (model_pid == 0) {
        setsid();
        close(pipe_fd[0]);

        dup2(pipe_fd[1], STDOUT_FILENO);
        dup2(pipe_fd[1], STDERR_FILENO);
        close(pipe_fd[1]);

        execl("/bin/bash", "bash", "-c", model_cmd.c_str(), nullptr);
        perror("execl failed");
        exit(1);
    }

    close(pipe_fd[1]);
    isRunning = true;
    FRC_INFO("[switch_model.StartProcess] model started as background daemon (PID = " << model_pid << ")");
    logGAE->publisher("model started as background daemon (PID = " + std::to_string(model_pid) + ")", 1);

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
        FRC_ERROR("[switch_model.StartProcess] Log thread exited, isRunning reset to false");
    });
    log_thread.detach();
}

void StopProcess() {
    FRC_INFO("[switch_model.StopProcess] Stopping model process");
    if (!isRunning || model_pid < 0) {
        if (!isRunning) FRC_WARN("[switch_model.StopProcess] predefine:model_not_running");
        if (model_pid < 0) FRC_WARN("[switch_model.StopProcess] predefine:model_pid_invalid");
        return;
    }

    kill(-model_pid, SIGKILL);
    int status;
    waitpid(model_pid, &status, 0);
    close(pipe_fd[0]);
    FRC_INFO("[switch_model.StopProcess] model process stopped");
    logGAE->publisher("model process stopped", 1);

    isRunning = false;
    model_pid = -1;
}

void ModelHandler(const WR_GAE_ModelSwitch_Msg& msg) {
    std::cout << "===============================================" << std::endl;
    std::cout << "cmds: " << msg.cmds << std::endl;
    std::cout << "timestamp: " << msg.timestamp << std::endl;
    std::cout << "===============================================" << std::endl;
    logGAE->publisher("ModelSwitch signal received.", 1);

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
    tools::addCommonRobotOptions(options);
    
    options.add_options("program")
      ("m,mode", "Mode: sim2mujoco or sim2real", cxxopts::value<std::string>()->default_value("sim2real"))
      ("headless", "Run in headless mode (no GUI)", cxxopts::value<bool>()->default_value("false"))
      ("d,device", "Device to use: cpu or cuda", cxxopts::value<std::string>()->default_value("cuda"))
      ("engine", "Inference engine type: libtorch | tensorrt", cxxopts::value<std::string>()->default_value("tensorrt"))
      ("precision", "Inference precision: fp32 | fp16 | int8", cxxopts::value<std::string>()->default_value("fp32"))
      ("webctrl", "Run in web contrl mode", cxxopts::value<bool>()->default_value("false"));

    g_result = options.parse(argc, argv);

    std::string config_name = g_result["config"].as<std::string>();
    cfg = tools::loadConfig(config_name);

    if (!update_cyclone_interface()) {
        return -1;
    }

    logGAE = std::make_shared<LogGAE>();
    logGAE->publisher("Program switch_model started.", 1);
    FRC_INFO("[switch_model.main] Program switch_model started ...");
    
    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id); 
    fault_code_publisher_ = std::make_unique<custom::ChannelPublisher<WR_GAE_FaultCode_Msg>>(
        cfg->fault_code_topic, 
        &WR_GAE_FaultCode_Msg_desc
    );
    fault_code_publisher_->InitChannel();
    
    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id); 
    inference_publisher_ = std::make_unique<custom::ChannelPublisher<WR_GAE_Inference_Msg>>(
        cfg->inference_topic, 
        &WR_GAE_Inference_Msg_desc
    );
    inference_publisher_->InitChannel();
    
    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id); 
    model_response_publisher_ = std::make_unique<custom::ChannelPublisher<WR_GAE_ModelSwitch_Msg>>(
        cfg->model_switch_response_topic, 
        &WR_GAE_ModelSwitch_Msg_desc
    );
    model_response_publisher_->InitChannel();
    
    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id); 
    web_cmds_publisher_ = std::make_unique<custom::ChannelPublisher<WR_GAE_WebCmds_Msg>>(
        cfg->web_cmds_response_topic, 
        &WR_GAE_WebCmds_Msg_desc
    );
    web_cmds_publisher_->InitChannel();
    
    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id); 
    spec_cmds_publisher_ = std::make_unique<custom::ChannelPublisher<WR_GAE_SpecCmds_Msg>>(
        cfg->spec_cmds_response_topic, 
        &WR_GAE_SpecCmds_Msg_desc
    );
    spec_cmds_publisher_->InitChannel();

    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id);
    web_command_subscriber_ = std::make_unique<custom::ChannelSubscriber<WR_GAE_ModelSwitch_Msg>>(
        cfg->model_switch_topic, 
        &WR_GAE_ModelSwitch_Msg_desc,
        ModelHandler
    );
    web_command_subscriber_->InitChannel(); 

    while (true) {
        std::this_thread::sleep_for(std::chrono::seconds(1));
    }

    return 0;
}
