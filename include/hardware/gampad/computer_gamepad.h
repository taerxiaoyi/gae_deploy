#pragma once

#include <array>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <SDL2/SDL.h>
#include "utility/logger.h"
#include "utility/project_path_resolver.h"
#include "hardware/common_gamepad.h"
#include "hardware/common_gamepad_wireless_codec.h"
#include "hardware/gampad/logitech_gamepad.h"
#include "hardware/gampad/unitree_gamepad.h"

class ComputerGamepad {
public:
  ComputerGamepad(int controller_id, float dead_zone, const std::string& output_type)
  : controller_id_(controller_id),
    dead_zone_(dead_zone),
    output_type_(output_type)
  {
  }

  ~ComputerGamepad() {
    stop();
  }

  bool start() {
    if (running_) return true;

    SDL_SetHint(SDL_HINT_NO_SIGNAL_HANDLERS, "1");
    if (SDL_InitSubSystem(SDL_INIT_GAMECONTROLLER) != 0) {
      FRC_ERROR("[ComputerGamepad.start] SDL initialization failed: " << SDL_GetError());
      return false;
    }
    sdl_initialized_ = true;
    
    std::string gamecontrollerdb_path = getPath("include/hardware/gamepad/gamecontrollerdb.txt");
    SDL_GameControllerAddMappingsFromFile(gamecontrollerdb_path.c_str());

    controller_ = SDL_GameControllerOpen(controller_id_);
    if (controller_ == nullptr) {
      FRC_ERROR("[ComputerGamepad.start] Failed to open controller " << controller_id_ << ": " << SDL_GetError());
      stop();
      return false;
    }

    running_ = true;
    connected_ = true;
    polling_thread_ = std::thread(&ComputerGamepad::poll, this);

    const char* controller_name = SDL_GameControllerName(controller_);
    FRC_HIGHLIGHT("[ComputerGamepad.start] Connected: "
                  << (controller_name == nullptr ? "unknown" : controller_name)
                  << ", id=" << controller_id_
                  << ", output_type=" << output_type_);
    return true;
  }

  void stop() {
    running_ = false;
    if (polling_thread_.joinable()) polling_thread_.join();

    if (controller_ != nullptr) {
      SDL_GameControllerClose(controller_);
      controller_ = nullptr;
    }
    connected_ = false;

    if (sdl_initialized_) {
      SDL_QuitSubSystem(SDL_INIT_GAMECONTROLLER);
      sdl_initialized_ = false;
    }
  }

  bool isConnected() const {
    return connected_.load();
  }

  bool getWirelessRemote(std::array<uint8_t, 40>& wireless_remote) const {
    CommonGamepad gamepad;
    {
      std::lock_guard<std::mutex> lock(gamepad_mutex_);
      gamepad = gamepad_;
    }

    wireless_remote.fill(0);
    if (output_type_ == "unitree") {
      packUnitree(gamepad, wireless_remote);
      return true;
    }
    if (output_type_ == "logitech") {
      packLogitech(gamepad, wireless_remote);
      return true;
    }
    if (output_type_ == "common_gamepad") {
      common_gamepad_wireless::packCommonGamepadToWirelessRemote(gamepad, wireless_remote.data());
      return true;
    }
    return false;
  }

private:
  static float normalizeAxis(Sint16 value) {
    constexpr float kMaxAxis = 32767.0f;
    return std::max(-1.0f, static_cast<float>(value) / kMaxAxis);
  }

  float applyDeadZone(float value) const {
    return std::fabs(value) < dead_zone_ ? 0.0f : value;
  }

  void poll() {
    while (running_) {
      SDL_GameControllerUpdate();
      if (SDL_GameControllerGetAttached(controller_) == SDL_FALSE) {
        connected_ = false;
        FRC_WARN("[ComputerGamepad.poll] Controller disconnected");
        break;
      }

      CommonGamepad gamepad;
      gamepad.lx = applyDeadZone(normalizeAxis(SDL_GameControllerGetAxis(controller_, SDL_CONTROLLER_AXIS_LEFTX)));
      gamepad.ly = - applyDeadZone(normalizeAxis(SDL_GameControllerGetAxis(controller_, SDL_CONTROLLER_AXIS_LEFTY)));
      gamepad.rx = applyDeadZone(normalizeAxis(SDL_GameControllerGetAxis(controller_, SDL_CONTROLLER_AXIS_RIGHTX)));
      gamepad.ry = applyDeadZone(normalizeAxis(SDL_GameControllerGetAxis(controller_, SDL_CONTROLLER_AXIS_RIGHTY)));
      gamepad.lt = std::max(0.0f, applyDeadZone(normalizeAxis(SDL_GameControllerGetAxis(controller_, SDL_CONTROLLER_AXIS_TRIGGERLEFT))));
      gamepad.rt = std::max(0.0f, applyDeadZone(normalizeAxis(SDL_GameControllerGetAxis(controller_, SDL_CONTROLLER_AXIS_TRIGGERRIGHT))));

      updateButtons(gamepad);
      {
        std::lock_guard<std::mutex> lock(gamepad_mutex_);
        gamepad_ = gamepad;
      }

      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    running_ = false;
  }

  void updateButtons(CommonGamepad& gamepad) const {
    auto pressed = [this](SDL_GameControllerButton button) {
      return SDL_GameControllerGetButton(controller_, button) != 0;
    };

    gamepad.A.update(pressed(SDL_CONTROLLER_BUTTON_A));
    gamepad.B.update(pressed(SDL_CONTROLLER_BUTTON_B));
    gamepad.X.update(pressed(SDL_CONTROLLER_BUTTON_X));
    gamepad.Y.update(pressed(SDL_CONTROLLER_BUTTON_Y));
    gamepad.LB.update(pressed(SDL_CONTROLLER_BUTTON_LEFTSHOULDER));
    gamepad.RB.update(pressed(SDL_CONTROLLER_BUTTON_RIGHTSHOULDER));
    gamepad.start.update(pressed(SDL_CONTROLLER_BUTTON_START));
    gamepad.back.update(pressed(SDL_CONTROLLER_BUTTON_BACK));
    gamepad.up.update(pressed(SDL_CONTROLLER_BUTTON_DPAD_UP));
    gamepad.down.update(pressed(SDL_CONTROLLER_BUTTON_DPAD_DOWN));
    gamepad.left.update(pressed(SDL_CONTROLLER_BUTTON_DPAD_LEFT));
    gamepad.right.update(pressed(SDL_CONTROLLER_BUTTON_DPAD_RIGHT));

    gamepad.LT.update(gamepad.lt > 0.5f);
    gamepad.RT.update(gamepad.rt > 0.5f);
    gamepad.L1.update(gamepad.LB.pressed);
    gamepad.R1.update(gamepad.RB.pressed);
    gamepad.L2.update(gamepad.LT.pressed);
    gamepad.R2.update(gamepad.RT.pressed);
    gamepad.select.update(gamepad.back.pressed);
  }

  static void packLogitech(const CommonGamepad& gamepad, std::array<uint8_t, 40>& wireless_remote) {
    wlrobot::common::REMOTE_DATA_RX remote{};
    remote.data.buttons.components.A = gamepad.A.pressed;
    remote.data.buttons.components.B = gamepad.B.pressed;
    remote.data.buttons.components.X = gamepad.X.pressed;
    remote.data.buttons.components.Y = gamepad.Y.pressed;
    remote.data.buttons.components.U = gamepad.up.pressed;
    remote.data.buttons.components.D = gamepad.down.pressed;
    remote.data.buttons.components.L = gamepad.left.pressed;
    remote.data.buttons.components.R = gamepad.right.pressed;
    remote.data.buttons.components.LB = gamepad.LB.pressed;
    remote.data.buttons.components.RB = gamepad.RB.pressed;
    remote.data.buttons.components.LT = gamepad.LT.pressed;
    remote.data.buttons.components.RT = gamepad.RT.pressed;
    remote.data.buttons.components.BACK = gamepad.back.pressed;
    remote.data.buttons.components.START = gamepad.start.pressed;
    remote.data.left_x = gamepad.lx;
    remote.data.left_y = gamepad.ly;
    remote.data.right_x = gamepad.rx;
    remote.data.right_y = gamepad.ry;
    std::memcpy(wireless_remote.data(), remote.raw, wireless_remote.size());
  }

  static void packUnitree(const CommonGamepad& gamepad, std::array<uint8_t, 40>& wireless_remote) {
    unitree::common::REMOTE_DATA_RX remote{};
    remote.RF_RX.head[0] = 0xFE;
    remote.RF_RX.head[1] = 0xEF;
    remote.RF_RX.btn.components.A = gamepad.A.pressed;
    remote.RF_RX.btn.components.B = gamepad.B.pressed;
    remote.RF_RX.btn.components.X = gamepad.X.pressed;
    remote.RF_RX.btn.components.Y = gamepad.Y.pressed;
    remote.RF_RX.btn.components.up = gamepad.up.pressed;
    remote.RF_RX.btn.components.down = gamepad.down.pressed;
    remote.RF_RX.btn.components.left = gamepad.left.pressed;
    remote.RF_RX.btn.components.right = gamepad.right.pressed;
    remote.RF_RX.btn.components.L1 = gamepad.L1.pressed;
    remote.RF_RX.btn.components.R1 = gamepad.R1.pressed;
    remote.RF_RX.btn.components.L2 = gamepad.L2.pressed;
    remote.RF_RX.btn.components.R2 = gamepad.R2.pressed;
    remote.RF_RX.btn.components.start = gamepad.start.pressed;
    remote.RF_RX.btn.components.select = gamepad.select.pressed;
    remote.RF_RX.lx = gamepad.lx;
    remote.RF_RX.ly = gamepad.ly;
    remote.RF_RX.rx = gamepad.rx;
    remote.RF_RX.ry = gamepad.ry;
    remote.RF_RX.L2 = gamepad.lt;
    std::memcpy(wireless_remote.data(), remote.buff, wireless_remote.size());
  }

private:
  int controller_id_;
  float dead_zone_;
  std::string output_type_;
  bool sdl_initialized_{false};
  SDL_GameController* controller_{nullptr};
  std::atomic<bool> running_{false};
  std::atomic<bool> connected_{false};
  std::thread polling_thread_;
  mutable std::mutex gamepad_mutex_;
  CommonGamepad gamepad_;
};

