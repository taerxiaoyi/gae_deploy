#pragma once

#include <atomic>
#include <thread>
#include <sstream>
#include <httplib.h>
#include "utility/tools.h"
#include "hardware/command.h"
#include "config/BaseRobotConfig.h"
#include "runtime/runtime_status.h"

class HttpControlServer {
public:
    HttpControlServer(std::shared_ptr<const BaseRobotConfig> cfg);
    ~HttpControlServer();

    void startHttpServer();
    void stopHttpServer();
    bool isCommandRequested(hardware::Command command) const;

private:
  void initHttpServer();
  
private:
  std::shared_ptr<const BaseRobotConfig> cfg_; 
  std::unique_ptr<httplib::Server> http_server_;
  std::thread http_server_thread_;
  std::atomic<bool> is_running_{false};

  std::atomic<bool> http_ready_requested_{false};
  std::atomic<bool> http_start_requested_{false};
  std::atomic<bool> http_emergency_stop_requested_{false};
  HttpControlConfig http_control_cfg_;
};