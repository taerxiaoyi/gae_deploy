#include "http/http_control_server.h"

HttpControlServer::HttpControlServer(std::shared_ptr<const BaseRobotConfig> cfg)
: cfg_(cfg),
  http_control_cfg_(cfg->getHttpControlConfig())
{
  initHttpServer();
}

void HttpControlServer::initHttpServer() {
  if (http_control_cfg_.port <= 0 || http_control_cfg_.port > 65535) {
    FRC_ERROR("[HttpControlServer.initHttpServer] http_port must be in range 1-65535");
    throw std::runtime_error("http_port must be in range 1-65535");
  }
  if (http_control_cfg_.bind_address.empty()) {
    FRC_ERROR("[HttpControlServer.initHttpServer] http_bind_address must not be empty");
    throw std::runtime_error("http_bind_address must not be empty");
  }

  http_server_ = std::make_unique<httplib::Server>();
  http_server_->set_default_headers({
    {"Access-Control-Allow-Origin", "*"},
    {"Access-Control-Allow-Headers", "Authorization, Content-Type"},
    {"Access-Control-Allow-Methods", "GET, POST, OPTIONS"},
    {"Access-Control-Allow-Private-Network", "true"}
  });

  http_server_->Options(R"(/api/v1/.*)",
    [](const httplib::Request&, httplib::Response& response) {
      response.status = 204;
    });

  auto authorized = [this](const httplib::Request& request) {
    if (http_control_cfg_.access_token.empty()) return true;
    return request.get_header_value("Authorization") == "Bearer " + http_control_cfg_.access_token;
  };

  auto registerCommand = [this, authorized](
      const char* path,
      std::atomic<bool>& command,
      const char* command_name) {
    http_server_->Post(path,
      [authorized, &command, command_name](
          const httplib::Request& request,
          httplib::Response& response) {
        if (!authorized(request)) {
          tools::setJsonResponse(response, 401, R"({"success":false,"message":"unauthorized"})");
          return;
        }

        command.store(true, std::memory_order_release);
        std::ostringstream body;
        body << R"({"success":true,"accepted":true,"command":")" << command_name << R"("})";
        tools::setJsonResponse(response, 202, body.str());
      });
  };

  http_server_->Get("/api/v1/ping",
    [](const httplib::Request&, httplib::Response& response) {
      tools::setJsonResponse(response, 200, R"({"success":true})");
    });

  http_server_->Get("/api/v1/control/status",
    [this, authorized](const httplib::Request& request, httplib::Response& response) {
      if (!authorized(request)) {
        tools::setJsonResponse(response, 401, R"({"success":false,"message":"unauthorized"})");
        return;
      }

      std::ostringstream body;
      body << R"({"success":true,"requests":{"ready":)"
           << (http_ready_requested_.load(std::memory_order_acquire)
                   ? "true" : "false")
           << R"(,"start":)"
           << (http_start_requested_.load(std::memory_order_acquire)
                   ? "true" : "false")
           << R"(,"emergency_stop":)"
           << (http_emergency_stop_requested_.load(
                   std::memory_order_acquire) ? "true" : "false")
           << "}}";
      tools::setJsonResponse(response, 200, body.str());
    });
  
  http_server_->Get("/api/v1/runtime/status",
  [this, authorized](const httplib::Request& request,
                     httplib::Response& response) {
    if (!authorized(request)) {
      tools::setJsonResponse(
          response,
          401,
          R"({"success":false,"message":"unauthorized"})");
      return;
    }

    std::ostringstream body;
    body << R"({"success":true,"runtime":)"
         << RuntimeStatus::instance().toJson()
         << "}";

    tools::setJsonResponse(response, 200, body.str());
  });

  http_server_->Get("/api/v1/mocap/frames",
  [authorized](const httplib::Request& request,
               httplib::Response& response) {
    if (!authorized(request)) {
      tools::setJsonResponse(
          response,
          401,
          R"({"success":false,"message":"unauthorized"})");
      return;
    }

    std::ostringstream body;
    body << R"({"success":true,"frames":)"
         << RuntimeStatus::instance().mocapFramesToJson()
         << "}";

    tools::setJsonResponse(response, 200, body.str());
  });

  registerCommand("/api/v1/robot/ready", http_ready_requested_, "ready");
  registerCommand("/api/v1/policy/start", http_start_requested_, "start");
  registerCommand("/api/v1/robot/emergency-stop", http_emergency_stop_requested_, "emergency_stop");

  FRC_INFO("[HttpControlServer.initHttpServer] HTTP control initialized");
  if (http_control_cfg_.access_token.empty()) FRC_WARN("[HttpControlServer.initHttpServer] HTTP access token is empty");
}

void HttpControlServer::startHttpServer() {
  if (!http_server_ || http_server_thread_.joinable()) return;

  is_running_ = true;
  http_server_thread_ = std::thread([this]() {
    FRC_HIGHLIGHT("[HttpControlServer.startHttpServer] HTTP control listening on http://" << http_control_cfg_.bind_address << ':' << http_control_cfg_.port);
    const bool result = http_server_->listen(http_control_cfg_.bind_address.c_str(), http_control_cfg_.port);
    if (!result && is_running_) {
      FRC_ERROR("[HttpControlServer.startHttpServer] Failed to listen on " << http_control_cfg_.bind_address << ':' << http_control_cfg_.port);
    }
    is_running_ = false;
  });
}

void HttpControlServer::stopHttpServer() {
  is_running_ = false;
  if (http_server_) http_server_->stop();
  if (http_server_thread_.joinable()) http_server_thread_.join();
}

bool HttpControlServer::isCommandRequested(hardware::Command command) const {
  switch (command)
  {
    case hardware::Command::MoveToReadyPose:
      return http_ready_requested_.load(std::memory_order_acquire);

    case hardware::Command::StartPolicy:
      return http_start_requested_.load(std::memory_order_acquire);

    case hardware::Command::EmergencyStop:
      return http_emergency_stop_requested_.load(std::memory_order_acquire);

    default:
      return false;
  }
}

HttpControlServer::~HttpControlServer() {
  stopHttpServer();
}


