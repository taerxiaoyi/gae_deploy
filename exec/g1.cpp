#include <csignal>
#include "sim2/base_env.h"
#include "hardware/listener.h"
#include "runtime/runtime_status.h"
#ifdef USE_UNITREE_SDK
#include "sim2/real/sim2real_env.h"
#endif
#include "state_machine/StateMachine.h"
#ifdef USE_GLFW
#include "sim2/simulator/sim2mujoco_env.h"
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
    runtime_status_ = std::make_shared<RuntimeStatus>(cfg);
    runtime_status_->setRuntimeInfo(mode, inference_engine_type, precision, device);
    
    state_machine_ = std::make_shared<StateMachine>(cfg, device, registers, inference_engine_type, precision);
    listener_ = std::make_shared<Listener>(cfg);
    if(mode == "sim2mujoco" || cfg->enable_sim2real_keyboard_control) listener_->setKeyboardCallback(std::bind(&StateMachine::handleKeyboardInput, state_machine_.get(), std::placeholders::_1));
    if(mode == "sim2real") listener_->setGamepadCallback(std::bind(&StateMachine::handleGamepadInput, state_machine_.get(), std::placeholders::_1));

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

    listener_->start();
  }

  void update_runtime_phase(RuntimePhase phase){
    if (runtime_status_) runtime_status_->setPhase(phase);
  }

  bool zero_torque_state(){
    update_runtime_phase(RuntimePhase::SendingZeroTorqueAndWaitingReadyPoseSignal);
    return hu_env_->zeroTorqueState();
  }

  bool move_hands_to_default_pose(){
    update_runtime_phase(RuntimePhase::MovingHandsToSafePose);
    return hu_env_->moveHandsToClosePos();
  }

  bool move_to_default_pose(){
    update_runtime_phase(RuntimePhase::MovingToDefaultPose);
    return hu_env_->moveToDefaultPos();
  }

  bool default_pos_state(){
    update_runtime_phase(RuntimePhase::WaitingStartSignal);
    return hu_env_->defaultPosState();
  }

  void run(){
    update_runtime_phase(RuntimePhase::PolicyRunning);
    hu_env_->run();
  }

  ~Controller(){
    update_runtime_phase(RuntimePhase::Stopped);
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
  std::shared_ptr<RuntimeStatus> runtime_status_ = nullptr;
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

  // create printing log folder
  std::string log_path = tools::createLogFolder("log");
  GlobalSettings::setLogEnabled(true);
  GlobalSettings::setLogPath(log_path);
  DBG_INFO("Log save to: " << GlobalSettings::getLogPath());

  ProgramOptions opts;
  std::string exec_name = tools::getExecFileName(argv);

  try {
    cxxopts::Options options(exec_name, "Run Mujoco-based simulation or Real for Human Legged Robot.");
    tools::addCommonRobotOptions(options);
    
    options.add_options("program")
      ("m,mode", "Mode: sim2mujoco or sim2real", cxxopts::value<std::string>())
      ("headless", "Run in headless mode (no GUI)", cxxopts::value<bool>()->default_value("false"))
      ("d,device", "Device to use: cpu | cuda | gpu | npu", cxxopts::value<std::string>()->default_value("cpu"))
      ("engine", "Inference engine type: libtorch | tensorrt | openvino", cxxopts::value<std::string>()->default_value("libtorch"))
      ("precision", "Inference precision: fp32 | fp16 | int8", cxxopts::value<std::string>()->default_value("fp32"))
      ("no_default_pose", "disable move to default pose", cxxopts::value<bool>()->default_value("false"))
      ("enable_zero_torque", "enable zero torque", cxxopts::value<bool>()->default_value("false"))
      ("log", "Enable robot data logging", cxxopts::value<bool>()->default_value("false"))
      ("log_name", "Suffix for the log folder (e.g., run1 -> time_run1)", cxxopts::value<std::string>()->default_value(""))
      ("gimbal", "Enable head gimbal", cxxopts::value<bool>()->default_value("false"))
      ("robotue", "Enable robot ue control", cxxopts::value<bool>()->default_value("false"));

    auto result = options.parse(argc, argv);
    if(tools::handleCommonCliFlow(result, options)) return 0;
    if(!tools::getCommonOpts(opts, result)) return -1;
    if (!result.count("mode")) {
      FRC_INFO("[Main] \n" << options.help());
      return 0;
    }
    
    // parse arguments
    opts.mode                     = result["mode"].as<std::string>();
    opts.headless                 = result["headless"].as<bool>();
    opts.device                   = result["device"].as<std::string>();
    opts.inference_engine_type    = result["engine"].as<std::string>();
    opts.precision                = result["precision"].as<std::string>();
    opts.no_default_pose          = result["no_default_pose"].as<bool>();
    opts.enable_zero_torque       = result["enable_zero_torque"].as<bool>();
    opts.enable_log               = result["log"].as<bool>();
    opts.log_name                 = result["log_name"].as<std::string>();
    opts.enable_gimbal            = result["gimbal"].as<bool>();
    opts.enable_robot_ue5_control = result["robotue"].as<bool>();

    // lowercase string args
    cli::to_lower(opts.mode);
    cli::to_lower(opts.device);
    cli::to_lower(opts.inference_engine_type);
    cli::to_lower(opts.precision);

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
    tools::adjustConfigByOpts(config, opts);
    if(config->robot_id > 0) FRC_HIGHLIGHT("[Main] Create Robot with id: "<< config->robot_id);

    // save log path
    config->log_path = log_path;
    GlobalSettings::setLogEnabled(config->enable_print_log);

    auto registers = config->task_registers;
    DBG_INFO("[Main] Available Tasks: " << tools::formatRegisters(registers));
    
    controller = std::make_unique<Controller>(opts.net, opts.mode, registers, config, opts.device, 
                                              opts.headless, opts.inference_engine_type, opts.precision);

    // Enter the zero torque state, press the start key to continue executing
    if(!controller->zero_torque_state()){
      close_all_threads(200);
      return 0;
    }
    // Move hands to close pose 
    if(!controller->move_hands_to_default_pose()){
      close_all_threads(200);
      return 0;
    }
    // Move to the default position
    if(!controller->move_to_default_pose()){
      close_all_threads(200);
      return 0;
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
