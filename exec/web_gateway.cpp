#include <string>
#include <set>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <ifaddrs.h>
#include <arpa/inet.h>
#include <net/if.h>
#include <httplib.h>
#include <filesystem>
#include "utility/tools.h"

struct WebGatewayOptions {
  int port;
  int robot_port;

  std::string config_name;
  std::string bind_address;
  std::string web_directory;
  std::string robot_host;
  std::string panel_token;
  std::string robot_token;
};

class WebGateway {
public:
  WebGateway(const WebGatewayOptions& options)
  : options_(options)
  {
    initHttpServer();
  }

  bool run() {
    printAccessAddresses();
    FRC_INFO("[WebGateway.run] Robot HTTP: http://" << options_.robot_host << ':' << options_.robot_port);
    FRC_INFO("[WebGateway.run] Config: " << options_.config_name);
    FRC_INFO("[WebGateway.run] Web directory: " << std::filesystem::absolute(options_.web_directory));

    if (options_.panel_token.empty()) {
      FRC_WARN("[WebGateway.run] PANEL_ACCESS_TOKEN is empty");
    }

    const bool result = http_server_.listen(options_.bind_address.c_str(), options_.port);
    if (!result) {
      FRC_ERROR("[WebGateway.run] Failed to listen on " << options_.bind_address << ':' << options_.port
                << ", the port may already be in use");
    }
    return result;
  }

private:
  void printAccessAddresses() const {
    if (options_.bind_address != "0.0.0.0") {
      FRC_HIGHLIGHT("[WebGateway.run] Panel address: http://" << options_.bind_address << ':' << options_.port);
      return;
    }

    FRC_INFO("[WebGateway.run] Listening on 0.0.0.0:" << options_.port << " (all IPv4 interfaces)");
    FRC_HIGHLIGHT("[WebGateway.run] Local panel: http://127.0.0.1:" << options_.port);

    ifaddrs* interfaces = nullptr;
    if (getifaddrs(&interfaces) != 0) {
      FRC_WARN("[WebGateway.run] Failed to get network interface addresses");
      return;
    }

    std::set<std::pair<std::string, std::string>> addresses;
    for (ifaddrs* interface = interfaces;
         interface != nullptr;
         interface = interface->ifa_next) {
      if (interface->ifa_addr == nullptr ||
          interface->ifa_addr->sa_family != AF_INET ||
          (interface->ifa_flags & IFF_UP) == 0 ||
          (interface->ifa_flags & IFF_LOOPBACK) != 0) {
        continue;
      }

      char address[INET_ADDRSTRLEN]{};
      const auto* socket_address = reinterpret_cast<const sockaddr_in*>(
          interface->ifa_addr);
      if (inet_ntop(AF_INET,
                    &socket_address->sin_addr,
                    address,
                    sizeof(address)) != nullptr) {
        addresses.emplace(interface->ifa_name, address);
      }
    }
    freeifaddrs(interfaces);

    for (const auto& [interface_name, address] : addresses) {
      FRC_HIGHLIGHT("[WebGateway.run] Network panel [" << interface_name
                    << "]: http://" << address << ':' << options_.port);
    }

    if (addresses.empty()) {
      FRC_WARN("[WebGateway.run] No external IPv4 address is currently available");
    }
  }

  void initHttpServer() {
    if (options_.port <= 0 || options_.port > 65535) {
      throw std::runtime_error("port must be in range 1-65535");
    }
    if (options_.robot_port <= 0 || options_.robot_port > 65535) {
      throw std::runtime_error("robot_port must be in range 1-65535");
    }
    if (options_.bind_address.empty()) {
      throw std::runtime_error("bind_address must not be empty");
    }
    if (options_.robot_host.empty()) {
      throw std::runtime_error("robot_host must not be empty");
    }
    if (!std::filesystem::is_directory(options_.web_directory)) {
      throw std::runtime_error("Web directory does not exist: " + options_.web_directory);
    }

    http_server_.set_default_headers({
      {"Cache-Control", "no-store"},
      {"X-Content-Type-Options", "nosniff"},
      {"X-Frame-Options", "DENY"}
    });

    registerGet("/panel/ping", "/api/v1/ping");
    registerGet("/panel/status", "/api/v1/runtime/status");
    registerGet("/panel/mocap", "/api/v1/mocap/frames");
    registerPost("/panel/ready", "/api/v1/robot/ready");
    registerPost("/panel/start", "/api/v1/policy/start");
    registerPost("/panel/emergency-stop", "/api/v1/robot/emergency-stop");
    registerPost("/panel/mocap/source/external", "/api/v1/mocap/source/external");
    registerPost("/panel/mocap/source/internal", "/api/v1/mocap/source/internal");

    if (!http_server_.set_mount_point("/", options_.web_directory)) {
      throw std::runtime_error("Failed to mount web directory: " + options_.web_directory);
    }
  }

  bool authorized(const httplib::Request& request) const {
    if (options_.panel_token.empty()) return true;
    return request.get_header_value("Authorization") == "Bearer " + options_.panel_token;
  }

  httplib::Headers robotHeaders() const {
    httplib::Headers headers;
    if (!options_.robot_token.empty()) {
      headers.emplace("Authorization", "Bearer " + options_.robot_token);
    }
    return headers;
  }

  void forward(const httplib::Request& request,
               httplib::Response& response,
               bool is_post,
               const std::string& internal_path) const {
    if (!authorized(request)) {
      response.status = 401;
      response.set_content(
          R"({"success":false,"message":"unauthorized"})",
          "application/json; charset=utf-8");
      return;
    }

    httplib::Client robot_client(options_.robot_host, options_.robot_port);
    robot_client.set_connection_timeout(2, 0);
    robot_client.set_read_timeout(3, 0);
    robot_client.set_write_timeout(3, 0);

    httplib::Result result;
    if (is_post) {
      const std::string content_type = request.get_header_value(
          "Content-Type", "application/json");
      result = robot_client.Post(
          internal_path, robotHeaders(), request.body, content_type);
    } else {
      result = robot_client.Get(internal_path, robotHeaders());
    }

    if (!result) {
      response.status = 502;
      response.set_content(
          R"({"success":false,"message":"robot HTTP service unavailable"})",
          "application/json; charset=utf-8");
      return;
    }

    response.status = result->status;
    response.set_content(
        result->body,
        result->get_header_value(
            "Content-Type", "application/json; charset=utf-8"));
  }

  void registerGet(const char* public_path, const char* internal_path) {
    http_server_.Get(
        public_path,
        [this, internal_path](const httplib::Request& request,
                              httplib::Response& response) {
          forward(request, response, false, internal_path);
        });
  }

  void registerPost(const char* public_path, const char* internal_path) {
    http_server_.Post(
        public_path,
        [this, internal_path](const httplib::Request& request,
                              httplib::Response& response) {
          forward(request, response, true, internal_path);
        });
  }

private:
  WebGatewayOptions options_;
  httplib::Server http_server_;
};

std::string getEnvironment(const char* name) {
  const char* value = std::getenv(name);
  return value == nullptr ? "" : value;
}

int main(int argc, char** argv) {
  ProgramOptions opts;
  std::string exec_name = tools::getExecFileName(argv);
  
  try {
    cxxopts::Options options(exec_name, "Run Web Gateway for robot control panel.");
    tools::addCommonRobotOptions(options);
    
    auto result = options.parse(argc, argv);
    if(tools::handleCommonCliFlow(result, options)) return 0;
    if(!tools::getCommonOpts(opts, result)) return -1;
    const auto config = tools::loadConfig(opts.config_name);

    auto web_gateway = config->getWebGateWayConfig();
    auto http_control = config->getHttpControlConfig();
    WebGatewayOptions gateway_options;
    gateway_options.config_name   = opts.config_name;
    gateway_options.bind_address  = web_gateway.bind_address;
    gateway_options.port          = web_gateway.port;
    gateway_options.web_directory = web_gateway.web_dir_path;
    gateway_options.panel_token   = web_gateway.access_token;

    gateway_options.robot_host    = http_control.bind_address;
    gateway_options.robot_port    = http_control.port;
    gateway_options.robot_token   = http_control.access_token;

    WebGateway gateway(gateway_options);
    return gateway.run() ? EXIT_SUCCESS : EXIT_FAILURE;
  } catch (const std::exception& error) {
    FRC_ERROR("[Main] " << error.what());
    return EXIT_FAILURE;
  }
}

