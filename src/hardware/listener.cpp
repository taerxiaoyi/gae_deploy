#include "hardware/listener.h"

void Listener::start() {
  if (isRunning_) return; 
  isRunning_ = true;
  keyboard_thread_ = std::thread(&Listener::listenKeyboard, this);
}

void Listener::stop() {
  isRunning_ = false;
}

void Listener::join() {
  if (keyboard_thread_.joinable())
    keyboard_thread_.join();
}

void Listener::listenKeyboard() {
  FRC_INFO("[Listener.kbd] predefine:press_z_exit");
  while (isRunning()) {
    if (kbhit()) {
      char c = getchar();

      // lowercase
      c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
      if (c != '\n') {
        keyboard_input_ = c;
        FRC_INFO("[Listener.kbd] Pressed Button: " << c);

        // exit keyboard listener
        if (c == 'z') {
          FRC_INFO("[Listener.kbd] Received 'z', stopping listener.");
          stop();
          break;
        }

        // callback func
        try {
          if (key_callback_) {
            key_callback_(c);
          }
        } catch (const std::exception& e) {
          FRC_ERROR("[Listener.kbd] Exception in key callback: " << e.what());
        }
      }
    } else {
      usleep(10000);  
    }
  }
  FRC_INFO("[Listener.kbd] predefine:keyboard_listener_terminated");
}

Listener::~Listener() {
  stop();
  join();
}
