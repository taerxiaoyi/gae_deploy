#include <filesystem>
#include <csignal>
#include "state_machine/StateMachine.h"
#include "hardware/listener.h"
#ifdef USE_GLFW
#include "sim2/simulator/sim2mujoco_env.h"
#endif
#ifdef USE_UNITREE_SDK
#include "sim2/real/sim2real_env.h"
#endif
#include "utility/cli.h"
#include "utility/tools.h"
#ifdef USE_ENCRYPTION
#include "hasp_watcher.h"
#endif

class Controller {
public:
  Controller(const std::string& net,
             const std::string& mode,
             const std::vector<std::pair<std::string, char>>& registers,
             std::shared_ptr<BaseRobotConfig> cfg,
             const std::string& device,
             bool headless,
             const std::string& inference_engine_type,
             const std::string& precision)
  {
    state_machine_ = std::make_shared<StateMachine>(cfg, device, registers, inference_engine_type, precision);
    listener_ = std::make_shared<Listener>(cfg);
    if(mode == "sim2mujoco" || cfg->enable_sim2real_keyboard_control) listener_->setKeyboardCallback(std::bind(&StateMachine::handleKeyboardInput, state_machine_.get(), std::placeholders::_1));
    if(mode == "sim2real") listener_->setGamepadCallback(std::bind(&StateMachine::handleGamepadInput, state_machine_.get(), std::placeholders::_1));
#ifdef USE_WEBCTRL
    listener_->setWebCommandCallback(std::bind(&StateMachine::handleWebCommandInput, state_machine_.get(), std::placeholders::_1));
#endif
    listener_->start();

#ifdef USE_UNITREE_SDK
    if (mode == "sim2real") hu_env_ = std::make_shared<Sim2RealEnv>(net, cfg, state_machine_);
#endif

#ifdef USE_GLFW
    if (mode == "sim2mujoco") hu_env_ = std::make_shared<Sim2MujocoEnv>(cfg, state_machine_);
#endif

    if (!hu_env_) {
      FRC_ERROR("[Controller.Const] Invalid or unsupported mode: " << mode);
      throw std::runtime_error("Invalid or unsupported mode: " + mode);
    }

    hu_env_->setHeadless(headless); 
    hu_env_->setUserInputPtr(listener_);
    state_machine_->setInputPtr(listener_);
  }

  bool zero_torque_state(){
    return hu_env_->zeroTorqueState();
  }

  bool move_hands_to_default_pose(){
    return hu_env_->moveHandsToClosePos();
  }

  bool move_to_default_pose(){
    return hu_env_->moveToDefaultPos();
  }

  bool default_pos_state(){
    return hu_env_->defaultPosState();
  }

  void run(){
    hu_env_->run();
  }

  ~Controller(){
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
std::unique_ptr<Controller> controller = nullptr;

void close_all_threads(int signum) {
  FRC_INFO("[Main] Interrupted with SIGINT: " << signum << "\n");
  controller.reset();
  std::exit(0);
}

int main(int argc, char** argv) {  
#ifdef USE_ENCRYPTION
  // check encryption
  if (!HaspWatcher::instance().start()) {
    FRC_ERROR("[Main] predefine:license_check_failed");
    return -1;
  }
  FRC_INFO("[Main] License OK, continue running ...");
#endif

  std::string exec_name = std::filesystem::path(argv[0]).filename().string();
  
  struct ProgramOptions {
    std::string mode;
    std::string config_name;
    std::string net;
    std::string inference_engine_type;
    std::string precision;
    std::string hands_type;
    std::string device;
    std::string topic_name;
    std::string lang;  
    bool headless;
    bool enable_log;
    bool hands_order_reversed;
    std::string log_name;
    bool enable_webctrl;
    bool no_default_pose;
  };
  ProgramOptions opts;
  
  std::string log_path = tools::createLogFolder("log");
  GlobalSettings::setLogEnabled(true);
  GlobalSettings::setLogPath(log_path);
  DBG_INFO("Log save to: " << GlobalSettings::getLogPath());

  try {
    cxxopts::Options options(exec_name, "Run Mujoco-based simulation or Real for Human Legged Robot.");
    tools::addCommonRobotOptions(options);
    
    options.add_options("program")
      ("m,mode", "Mode: sim2mujoco or sim2real", cxxopts::value<std::string>())
      ("headless", "Run in headless mode (no GUI)", cxxopts::value<bool>()->default_value("false"))
      ("d,device", "Device to use: cpu | cuda | gpu | npu", cxxopts::value<std::string>()->default_value("cpu"))
      ("engine", "Inference engine type: libtorch | tensorrt | openvino", cxxopts::value<std::string>()->default_value("libtorch"))
      ("precision", "Inference precision: fp32 | fp16 | int8", cxxopts::value<std::string>()->default_value("fp32"))
#ifdef USE_WEBCTRL
      ("webctrl", "Run in web control mode", cxxopts::value<bool>()->default_value("false"))
#endif
      ("no_default_pose", "disable move to default pose", cxxopts::value<bool>()->default_value("false"))
      ("log", "Enable robot data logging", cxxopts::value<bool>()->default_value("false"))
      ("log_name", "Suffix for the log folder (e.g., run1 -> time_run1)", cxxopts::value<std::string>()->default_value(""));

    auto result = options.parse(argc, argv);

    if(tools::handleCommonCliFlow(result, options)) return 0;
   
    if (!result.count("mode") || !result.count("config")) {
      FRC_INFO("[Main] \n" << options.help());
      return 0;
    }
    
    // parse arguments
    opts.mode                   = result["mode"].as<std::string>();
    opts.config_name            = result["config"].as<std::string>();
    opts.headless               = result["headless"].as<bool>();
    opts.net                    = result["net"].as<std::string>();
    opts.inference_engine_type  = result["engine"].as<std::string>();
    opts.precision              = result["precision"].as<std::string>();
    opts.hands_type             = result["hands_type"].as<std::string>();
    opts.device                 = result["device"].as<std::string>();
    opts.topic_name             = result["topic_name"].as<std::string>();
    opts.lang                   = result["lang"].as<std::string>();
    opts.enable_log             = result["log"].as<bool>();
    opts.log_name               = result["log_name"].as<std::string>();
    opts.hands_order_reversed   = result["hands_order_reversed"].as<bool>();
    opts.no_default_pose        = result["no_default_pose"].as<bool>();
#ifdef USE_WEBCTRL
    opts.enable_webctrl         = result["webctrl"].as<bool>();
#endif

    // lowercase string args
    cli::to_lower(opts.mode);
    cli::to_lower(opts.device);
    cli::to_lower(opts.inference_engine_type);
    cli::to_lower(opts.precision);
    cli::to_lower(opts.hands_type);
    cli::to_lower(opts.topic_name);

    std::vector<std::string> valid_modes;
#ifdef USE_UNITREE_SDK
    valid_modes.push_back("sim2real");
#endif
#ifdef USE_GLFW
    valid_modes.push_back("sim2mujoco");
#endif
    if(!cli::validate_option("mode", opts.mode, valid_modes)) return -1;
    valid_modes.clear();
#ifdef USE_TORCH
    valid_modes.push_back("libtorch");
#endif
#ifdef USE_TENSORRT
    valid_modes.push_back("tensorrt");
#endif
#ifdef USE_OPENVINO
    valid_modes.push_back("openvino");
#endif
    if(!cli::validate_option("engine", opts.inference_engine_type, valid_modes)) return -1;
#ifdef USE_OPENVINO
    // device validation depends on inference engine
    if (opts.inference_engine_type == "openvino") {
      auto valid_openvino_devices = tools::getOpenVINODevices();
      if(!cli::validate_option("device", opts.device, valid_openvino_devices)) return -1;
    }
#endif
    if (opts.inference_engine_type == "libtorch") if(!cli::validate_option("device_str", opts.device, {"cpu", "cuda"})) return -1;
    if(!cli::validate_option("precision", opts.precision, {"fp32", "fp16", "int8"})) return -1;
    if(!cli::validate_option("hands_type", opts.hands_type, {"box", "dex3", "wuji", "inspire_dfx", "brainco_revo2"})) return -1;
    if(!cli::validate_option("topic_name", opts.topic_name, {"mujoco", "rt"})) return -1;
    if(!cli::validate_option("lang", opts.lang, {"en", "zh"})) return -1;

    // set language
    GlobalSettings::setLanguage(GlobalSettings::parseLanguage(opts.lang));

    // sim2real: net args required
    if (opts.mode == "sim2real" && opts.net.empty()) {
      FRC_ERROR("[Main] Missing <net> argument for mode 'sim2real'.");
      FRC_ERROR("[Main] Usage: " << exec_name << " --mode sim2real --config g1_eman --net <interface>");
      return -1;
    }
  } catch (const std::exception& e) {
    FRC_ERROR("[Main] [Argument Parsing Error] " << e.what());
    return 1;
  }

  signal(SIGINT, close_all_threads);

  try {
    config = tools::loadConfig(opts.config_name);
    // change topic name according to topic name type
    if (opts.topic_name == "rt") {
      config->lowcmd_topic   = config->unitree_lowcmd_topic;
      config->lowstate_topic = config->unitree_lowstate_topic;
    } else {
      config->lowcmd_topic   = config->mujoco_lowcmd_topic;
      config->lowstate_topic = config->mujoco_lowstate_topic;
    }
    
    if (!opts.hands_type.empty()) config->hands_type = opts.hands_type;
    if (opts.enable_log) config->enable_log = opts.enable_log;
    if (!opts.log_name.empty()) config->log_name = opts.log_name;
    if (opts.hands_order_reversed) config->hands_order_reversed = opts.hands_order_reversed;
#ifdef USE_WEBCTRL
    if (opts.enable_webctrl){
      config->mocap_ue5_topic = config->mocap_ue5_web_topic;
      config->mocap_ue5_hands_topic = config->mocap_ue5_hands_web_topic;
      config->robot_ue5_topic = config->robot_ue5_web_topic;
      config->enable_webctrl = true;
    }
#endif
    if (opts.no_default_pose) {
      config->enable_zero_torque_state = false;
      config->enable_move_to_default_pose = false;
    }
    config->checkHandTypeValidity(config->hands_type);
    if(config->robot_id > 0) FRC_HIGHLIGHT("[Main] Create Robot with id: "<< config->robot_id);
    // save log path
    config->log_path = log_path;
    GlobalSettings::setLogEnabled(config->enable_print_log);

    auto registers = config->task_registers;
    DBG_INFO("[Main] Available Tasks: " << tools::formatRegisters(registers));
    
    controller = std::make_unique<Controller>(opts.net, opts.mode, registers, config, opts.device, 
                                              opts.headless, opts.inference_engine_type, opts.precision);
                                                
    // Enter the zero torque state, press the start key to continue executing
    if(config->enable_zero_torque_state){
      if(!controller->zero_torque_state()){
        close_all_threads(200);
        return 0;
      }
    }
    // Move hands to close pose 
    if(!controller->move_hands_to_default_pose()){
      close_all_threads(200);
      return 0;
    }
    if(config->enable_move_to_default_pose){
      // Move to the default position
      if(!controller->move_to_default_pose()){
        close_all_threads(200);
        return 0;
      }
    }
    // Enter the default position state, press the A key to continue executing
    if(!controller->default_pos_state()){
      close_all_threads(200);
      return 0;
    }

    controller->run();
    close_all_threads(200);
  } catch (const std::exception& e) {
    FRC_ERROR("[Main] Failed to construct Controller: " << e.what());
    return -1;
  }
  return 0;
}
