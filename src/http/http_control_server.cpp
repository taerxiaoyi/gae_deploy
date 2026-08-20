#include "http/http_control_server.h"

HttpControlServer::HttpControlServer(std::shared_ptr<const BaseRobotConfig> cfg)
: cfg_(cfg)
{
  initHttpServer();
}

void HttpControlServer::initHttpServer() {
  if (cfg_->http_port <= 0 || cfg_->http_port > 65535) {
    FRC_ERROR("[HttpControlServer.initHttpServer] http_port must be in range 1-65535");
    throw std::runtime_error("http_port must be in range 1-65535");
  }
  if (cfg_->http_bind_address.empty()) {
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
    if (cfg_->http_access_token.empty()) return true;
    return request.get_header_value("Authorization") == "Bearer " + cfg_->http_access_token;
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
  if (cfg_->http_access_token.empty()) FRC_WARN("[HttpControlServer.initHttpServer] HTTP access token is empty");
}

void HttpControlServer::startHttpServer() {
  if (!http_server_ || http_server_thread_.joinable()) return;

  is_running_ = true;
  http_server_thread_ = std::thread([this]() {
    FRC_HIGHLIGHT("[HttpControlServer.startHttpServer] HTTP control listening on http://" << cfg_->http_bind_address << ':' << cfg_->http_port);
    const bool result = http_server_->listen(cfg_->http_bind_address.c_str(), cfg_->http_port);
    if (!result && is_running_) {
      FRC_ERROR("[HttpControlServer.startHttpServer] Failed to listen on " << cfg_->http_bind_address << ':' << cfg_->http_port);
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


