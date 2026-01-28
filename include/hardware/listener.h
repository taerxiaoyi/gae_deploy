#pragma once

#include <cstring>
#include <atomic>
#include <cstdint>
#include <functional>
#include <thread>
#include <cctype>  
#include <stdexcept>
#include "hardware/conio.h"
#include "utility/logger.h"
#include "hardware/common_gamepad.h"
#include "hardware/gampad/parse_logitech.h"
#include "hardware/gampad/parse_unitree.h"
#include "config/BaseRobotConfig.h"
#include "tasks/utils/mocap/MocapUECMDData.h"
#ifdef USE_WEBCTRL
#include "client/msg/WebCmdsMsg.h"
#include "client/msg/SpecCmdsMsg.h"
#endif
#include "custom/robot/channel/channel_subscriber.hpp"
namespace custom = alan::robot::channel;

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
  void WebCommandHandler(const WR_GAE_WebCmds_Msg& msg);
  // register WebCommand callback
  void setWebCommandCallback(std::function<void(const WR_GAE_WebCmds_Msg&)> cb) {
    web_command_callback_ = std::move(cb);
  }
  WR_GAE_WebCmds_Msg  web_command_ = {WR_GAE_WebCmds_NONE, 0};

  void SpecCmdsHandler(const WR_GAE_SpecCmds_Msg& msg);
  WR_GAE_SpecCmds_Msg  spec_cmds_ = {WR_GAE_SpecCmds_NONE, 0};
#endif

  // set gamepad type
  void setGamepadType(const std::string& type) {
    gamepad_type_ = type;
    std::transform(gamepad_type_.begin(), gamepad_type_.end(), gamepad_type_.begin(), ::tolower);
    if (gamepad_type_ != "unitree" && gamepad_type_ != "logitech") {
      FRC_ERROR("[Listener.setGamepadType] Unknown gamepad type: " << type);
      throw std::runtime_error("Unknown gamepad type: " + type);
    }
    DBG_INFO("[Listener.setGamepadType] Set Gamepad type: " << gamepad_type_);
  }

  // update common gamepad value 
  void updateGamepadFromLowState(const uint8_t* buf, size_t len) {
    if (gamepad_type_ == "unitree"){
      parseUnitree(buf, len, gamepad_);
    }
    
    if(gamepad_type_ == "logitech"){
      parseLogitech(buf, len, gamepad_);
    }

    if (gamepad_.emergency_btn.pressed) {
      gamepad_.forceZero();
    } else {
      gamepad_.updateFilter();  
    }

    if(gamepad_callback_) gamepad_callback_(gamepad_);
  }

  void printGamepadStatus();

  CommonGamepad gamepad_;

private:
  void listenKeyboard();  // keyboard listening loop
  void MocapUECommandHandler(const MocapUECMDData_Msg& msg);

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
};


