#pragma once

#include <atomic>
#include <thread>
#include <cctype>
#include <cstdint>
#include <sstream>
#include <httplib.h>
#include <functional>
#include "utility/cli.h"
#include "hardware/conio.h"
#include "config/BaseRobotConfig.h"
#include "hardware/gampad/parse_logitech.h"
#include "hardware/gampad/parse_unitree.h"
#include "hardware/gampad/parse_common_gamepad.h"
#include "tasks/utils/mocap/MocapUECMDData.h"
#include "tasks/utils/mocap/RobotToUEData.h"
#ifdef USE_WEBCTRL
#include "client/msg/WebCmdsMsg.h"
#include "client/msg/SpecCmdsMsg.h"
#endif
#include "custom/robot/channel/channel_publisher.hpp"
#include "custom/robot/channel/channel_subscriber.hpp"
namespace custom = alan::robot::channel;

namespace httplib {
  class Server;
}

class Listener {
public:
  Listener(std::shared_ptr<const BaseRobotConfig> cfg);
  ~Listener();

  void start();                
  void stop();                
  void join();               
  bool isRunning() const { return isRunning_.load(); }
  
  char getKeyboardInput() const { return keyboard_input_.load(); }
  void clearKeyboardInput() { keyboard_input_.store('\0'); }

  // register keyboard callback
  void setKeyboardCallback(std::function<void(char)> cb) {
    key_callback_ = std::move(cb);
  }

  // register common gamepad callback
  void setGamepadCallback(std::function<void(const CommonGamepad&)> cb) {
    gamepad_callback_ = std::move(cb);
  }

#ifdef USE_WEBCTRL
  WR_GAE_WebCmds_Msg  web_command_ = {WR_GAE_WebCmds_NONE, 0};
  void WebCommandHandler(const WR_GAE_WebCmds_Msg& msg);

  WR_GAE_SpecCmds_Msg  spec_cmds_ = {WR_GAE_SpecCmds_NONE, 0};
  void SpecCmdsHandler(const WR_GAE_SpecCmds_Msg& msg);
#endif

  // set gamepad type
  void setGamepadType(const std::string& type);
  // update common gamepad value 
  void updateGamepadFromLowState(const uint8_t* buf, size_t len);
  void printGamepadStatus();
  CommonGamepad gamepad_;

  // sim2real btn related
  bool isMoveToDefaultPoseRequested() const;
  bool isStartPolicyRequested() const;
  bool isEmergencyStopRequested() const;

#ifdef USE_WEBCTRL
  bool isKillProgramRequested() const;
  bool isZeroRequested() const;
  bool isCrouchRequested() const;
#endif

private:
  void listenKeyboard();  // keyboard listening loop
  void MocapUECommandHandler(const MocapUECMDData_Msg& msg);
  void sendRobotUE5Control();
  void initHttpControl();
  void startHttpControl();
  void stopHttpControl();

private:
  std::shared_ptr<const BaseRobotConfig> cfg_; 
  std::atomic<bool> isRunning_{false};
  std::atomic<char> keyboard_input_ = {'\0'};
  std::thread keyboard_thread_;
  std::function<void(char)> key_callback_;
  
  std::string gamepad_type_;
  std::function<void(const CommonGamepad&)> gamepad_callback_;

#ifdef USE_WEBCTRL  
  std::function<void(const WR_GAE_WebCmds_Msg&)> web_command_callback_;
  std::unique_ptr<custom::ChannelSubscriber<WR_GAE_WebCmds_Msg>> web_command_subscriber_;
  std::unique_ptr<custom::ChannelSubscriber<WR_GAE_SpecCmds_Msg>> spec_cmds_subscriber_;
#endif

  // mocap CMD control
  std::unique_ptr<custom::ChannelSubscriber<MocapUECMDData_Msg>> mocap_ue_cmd_subscriber_; 
  MocapUECMDData_Msg mocap_ue_cmd_msg_{};

  // Robot UE5 control
  std::unique_ptr<custom::ChannelPublisher<RobotToUEData_Msg>> robot_ue5_publisher_; 

    // HTTP control
  std::unique_ptr<httplib::Server> http_server_;
  std::thread http_server_thread_;
  std::atomic<bool> http_ready_requested_{false};
  std::atomic<bool> http_start_requested_{false};
  std::atomic<bool> http_emergency_stop_requested_{false};
};


