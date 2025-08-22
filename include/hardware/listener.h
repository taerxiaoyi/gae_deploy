#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <thread>
#include "gamepad.hpp"

// 键盘与遥控器监听器
class Listener {
 public:
  Listener() = default;
  ~Listener();

  void start();                // 启动监听线程
  void stop();                 // 请求退出
  void join();                 // 等待线程退出
  bool isRunning() const { return isRunning_.load(); }
  
  char getKeyboardInput() const { return keyboard_input_.load(); }
  void clearKeyboardInput() { keyboard_input_.store('\0'); }

  // 注册键盘回调
  void setKeyboardCallback(std::function<void(char)> cb) {
    key_callback_ = std::move(cb);
  }

  // unitree official remote control
  unitree::common::Gamepad gamepad_;
  unitree::common::REMOTE_DATA_RX rx_;

 private:
  void listenKeyboard();  // 监听线程主函数

  std::atomic<bool> isRunning_{false};
  std::atomic<char> keyboard_input_ = {'\0'};
  std::thread keyboard_thread_;

  std::function<void(char)> key_callback_;
};

