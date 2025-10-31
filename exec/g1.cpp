#include <filesystem>
#include <csignal>
#include "state_machine/StateMachine.h"
#include "hardware/listener.h"
#ifdef USE_GLFW
#include "sim2/simulator/g1_sim2mujoco_env.h"
#endif
#ifdef USE_UNITREE_SDK
#include "sim2/real/g1_sim2real_env.h"
#endif
#include "utility/tools.h"
#include "utility/cxxopts.hpp"
#include "utility/logger.h"
#ifdef USE_ENCRYPTION
#include "hasp_watcher.h"
#endif

class G1Controller {
public:
  G1Controller(const std::string& net,
               const std::string& mode,
               const std::vector<std::pair<std::string, char>>& registers,
               std::shared_ptr<BaseRobotConfig> cfg,
               const std::string& hands_type,
               torch::Device device,
               bool headless,
               const std::string& inference_engine_type,
               const std::string& precision)
  {
    state_machine_ = std::make_shared<StateMachine>(cfg, device, registers, hands_type, inference_engine_type, precision);
    
#ifdef USE_UNITREE_SDK
    if (mode == "sim2real") hu_env_ = std::make_shared<G1Sim2RealEnv>(net, cfg, hands_type, state_machine_);
#endif 
#ifdef USE_GLFW    
    else if (mode == "sim2mujoco") hu_env_ = std::make_shared<G1Sim2MujocoEnv>(cfg, hands_type, state_machine_);
#endif  
    else {
      FRC_ERROR("[G1Controller.G1Controller] Invalid mode: " << mode);
      throw std::runtime_error("Invalid mode: " + mode);
    }

    listener_ = std::make_shared<Listener>();
    listener_->setKeyboardCallback(std::bind(&StateMachine::handleKeyboardInput, state_machine_.get(), std::placeholders::_1));
    listener_->setGamepadCallback(std::bind(&StateMachine::handleGamepadInput, state_machine_.get(), std::placeholders::_1));
    listener_->start();

    hu_env_->setHeadless(headless); 
    hu_env_->setUserInputPtr(listener_);
    state_machine_->setInputPtr(listener_);
  }

  void zero_torque_state(){
    hu_env_->zeroTorqueState();
  }

  void move_to_default_pose(){
    hu_env_->moveToDefaultPos();
  }

  void default_pos_state(){
    hu_env_->defaultPosState();
  }

  void run(){
    hu_env_->run();
  }

  ~G1Controller(){
    if(hu_env_) hu_env_->stop();
    if(listener_) {
      listener_->stop();
      listener_->join();
    }
  }
  
private:
  std::shared_ptr<Listener> listener_ = nullptr;
  std::shared_ptr<StateMachine> state_machine_ = nullptr;
  std::shared_ptr<BaseEnv> hu_env_ = nullptr;
};

std::shared_ptr<BaseRobotConfig> config = nullptr;
std::unique_ptr<G1Controller> controller = nullptr;

void close_all_threads(int signum) {
  FRC_INFO("Interrupted with SIGINT: " << signum << "\n");
  controller.reset();
  std::exit(0);
}

namespace cli
{ 
  inline void to_lower(std::string& s){
    std::transform(s.begin(), s.end(), s.begin(), ::tolower);
  }

  // 通用合法性检查模板
  inline bool validate_option(
      const std::string& name,
      const std::string& value,
      const std::vector<std::string>& valid_list)
  {
    if (std::find(valid_list.begin(), valid_list.end(), value) == valid_list.end()) {
      std::ostringstream oss;
      oss << "Available: ";
      for (size_t i = 0; i < valid_list.size(); ++i) {
        oss << valid_list[i];
        if (i != valid_list.size() - 1) oss << " | ";
      }
      FRC_ERROR("Invalid "<< name << ": " << value);
      FRC_ERROR(oss.str());
      return false;
    }
    return true;
  }
} // namespace cli

int main(int argc, char** argv) {  
  std::string exec_name = std::filesystem::path(argv[0]).filename().string();
  
  struct ProgramOptions {
    std::string mode;
    std::string config_name;
    std::string net;
    std::string inference_engine_type;
    std::string precision;
    std::string hands_type;
    std::string device_str;
    bool headless;
    torch::Device device = torch::kCPU;
  };
  ProgramOptions opts;

  try {
    cxxopts::Options options(exec_name, "Run Mujoco-based simulation Or Real for Human Legged Robot");
    options.add_options()
      ("m,mode", "Mode: sim2mujoco or sim2real", cxxopts::value<std::string>())
      ("c,config", "Config name: g1_eman", cxxopts::value<std::string>())
      ("headless", "Run in headless mode (no GUI)", cxxopts::value<bool>()->default_value("false"))
      ("d,device", "Device to use: cpu or cuda", cxxopts::value<std::string>()->default_value("cpu"))
      ("n,net", "Network interface name for sim2real", cxxopts::value<std::string>()->default_value("eth0"))
      ("engine", "Inference engine type: libtorch | tensorrt", cxxopts::value<std::string>()->default_value("libtorch"))
      ("precision", "Inference precision: fp32 | fp16 | int8", cxxopts::value<std::string>()->default_value("fp32"))
      ("hands_type", "hands_type type: box | dex3", cxxopts::value<std::string>()->default_value("box"))
      ("h,help", "Show help");

    auto result = options.parse(argc, argv);

    if (result.count("help") || !result.count("mode") || !result.count("config")) {
      FRC_INFO("\n" << options.help());
      return 0;
    }
#ifdef USE_ENCRYPTION
    // check encryption
    if (!HaspWatcher::instance().start()) {
      FRC_ERROR("[Main] License check failed, exiting...");
      return -1;
    }
    FRC_INFO("[Main] License OK, continue running...");
#endif
    // 读取参数
    opts.mode = result["mode"].as<std::string>();
    opts.config_name = result["config"].as<std::string>();
    opts.headless = result["headless"].as<bool>();
    opts.net = result["net"].as<std::string>();
    opts.inference_engine_type = result["engine"].as<std::string>();
    opts.precision = result["precision"].as<std::string>();
    opts.hands_type = result["hands_type"].as<std::string>();
    opts.device_str = result["device"].as<std::string>();

    cli::to_lower(opts.mode);
    cli::to_lower(opts.device_str);
    cli::to_lower(opts.inference_engine_type);
    cli::to_lower(opts.precision);
    cli::to_lower(opts.hands_type);

    std::vector<std::string> valid_modes;
#ifdef USE_UNITREE_SDK
    valid_modes = {"sim2real"};
#endif
#ifdef USE_GLFW
    valid_modes = {"sim2mujoco", "sim2real"};
#endif
    if(!cli::validate_option("mode", opts.mode, valid_modes)) return -1;
    if(!cli::validate_option("config_name", opts.config_name, {"g1_eman"})) return -1;
    if(!cli::validate_option("device_str", opts.device_str, {"cpu", "cuda"})) return -1;
    if(!cli::validate_option("inference_engine_type", opts.inference_engine_type, {"libtorch", "tensorrt"})) return -1;
    if(!cli::validate_option("precision", opts.precision, {"fp32", "fp16", "int8"})) return -1;
    if(!cli::validate_option("hands_type", opts.hands_type, {"box", "dex3"})) return -1;
    
    // sim2real 限制：必须带 net
    if (opts.mode == "sim2real" && opts.net.empty()) {
      FRC_ERROR("Missing <net> argument for mode 'sim2real'.");
      FRC_ERROR("Usage: " << exec_name << " --mode sim2real --config g1_eman --net <interface>");
      return -1;
    }

    // sim2real 限制：只支持 g1_eman，不支持 other config
    if (opts.mode == "sim2real" && opts.config_name != "g1_eman") {
      FRC_ERROR("Only 'g1_eman' is supported in sim2real mode.");
      return -1;
    }

    // select device
    if (opts.device_str == "cuda") {
      opts.device = tools::getDefaultDevice();
      if (opts.device.type() != torch::kCUDA) {
        FRC_WARN("CUDA requested, but not available. Falling back to CPU.");
        opts.device_str = "cpu";
      }
    }
  } catch (const std::exception& e) {
    FRC_ERROR("[Argument Parsing Error] " << e.what());
    return 1;
  }

  signal(SIGINT, close_all_threads);

  try {
    config = tools::loadConfig(opts.config_name);
    auto registers = config->task_registers;
    FRC_HIGHLIGHT("Available Tasks: " << registers);
    
    controller = std::make_unique<G1Controller>(opts.net, opts.mode, registers, config, opts.hands_type, opts.device, 
                                                opts.headless, opts.inference_engine_type, opts.precision);
                                                
    // Enter the zero torque state, press the start key to continue executing
    controller->zero_torque_state();
    // Move to the default position
    controller->move_to_default_pose();
    // Enter the default position state, press the A key to continue executing
    controller->default_pos_state();

    controller->run();

    close_all_threads(200);
  } catch (const std::exception& e) {
    FRC_ERROR("[main] Failed to construct G1Controller: " << e.what());
    return -1;
  }
  return 0;
}
