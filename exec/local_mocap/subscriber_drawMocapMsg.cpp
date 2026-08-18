#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <ifaddrs.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include "utility/tools.h"
#include "utility/logger.h"
#include "utility/cxxopts.hpp"
#include "config/BaseRobotConfig.h"
#include "tasks/utils/mocap/MocapMsgSubscriber.h"

std::shared_ptr<BaseRobotConfig> config = nullptr;
std::atomic<bool> g_running{true};

namespace {

constexpr std::size_t kPoseJointCountV1 = 15;
constexpr std::size_t kPoseJointCountV2 = 23;
constexpr std::size_t kMaxPoseJointCount = kPoseJointCountV2;
constexpr std::size_t kXyzValueCountV1 = kPoseJointCountV1 * 3;
constexpr std::size_t kQuaternionValueCountV1 = kPoseJointCountV1 * 4;
constexpr std::size_t kXyzValueCountV2 = kPoseJointCountV2 * 3;
constexpr std::size_t kQuaternionValueCountV2 = kPoseJointCountV2 * 4;
constexpr std::size_t kRootJointIndex15 = 0;
constexpr std::size_t kRootJointIndex23 = 0;

void HandleSignal(int signum) {
    g_running.store(false); 
    FRC_INFO("[subscriber_drawMocapMsg] Interrupted with SIGINT: " << signum );
    std::exit(0);
}

struct WebMocapFrame {
    float fps = 0.0f;
    int64_t timestamp = 0;
    std::size_t point_count = 0;
    std::size_t root_index = 0;
    std::array<float, kMaxPoseJointCount * 3> xyz{};
    std::array<float, kMaxPoseJointCount * 4> wxyz{};
    std::string message_version;
    std::string bone_version;
};

class FrameStore {
public:
    void Set(const MocapUE_Msg& frame, const std::string& message_version) {
        std::lock_guard<std::mutex> lock(mutex_);
        frame_ = {};
        frame_.fps = frame.fps;
        frame_.timestamp = frame.timestamp;
        frame_.point_count = kPoseJointCountV1;
        frame_.root_index = kRootJointIndex15;
        frame_.message_version = message_version;
        for (std::size_t i = 0; i < kXyzValueCountV1; ++i) frame_.xyz[i] = frame.xyz[i];
        for (std::size_t i = 0; i < kQuaternionValueCountV1; ++i) frame_.wxyz[i] = frame.wxyz[i];
        has_frame_ = true;
    }

    void Set(const MocapUE_MsgV2& frame, const std::string& message_version) {
        std::lock_guard<std::mutex> lock(mutex_);
        frame_ = {};
        frame_.fps = frame.fps;
        frame_.timestamp = frame.timestamp;
        frame_.point_count = kPoseJointCountV2;
        frame_.root_index = kRootJointIndex23;
        frame_.message_version = message_version;
        frame_.bone_version.assign(frame.bone_version, strnlen(frame.bone_version, sizeof(frame.bone_version)));
        for (std::size_t i = 0; i < kXyzValueCountV2; ++i) frame_.xyz[i] = frame.xyz[i];
        for (std::size_t i = 0; i < kQuaternionValueCountV2; ++i) frame_.wxyz[i] = frame.wxyz[i];
        has_frame_ = true;
    }

    bool Get(WebMocapFrame* frame) const {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!has_frame_) return false;
        if (frame) *frame = frame_;
        return true;
    }

private:
    mutable std::mutex mutex_;
    WebMocapFrame frame_{};
    bool has_frame_ = false;
};

void PrintMocapFrame(const MocapUE_Msg& msg) {
    std::cout << "======= Mocap 15-Point Frame Received =======" << std::endl;
    std::cout << "fps: " << msg.fps << std::endl;
    std::cout << "timestamp: " << msg.timestamp << std::endl;
    std::cout << "xyz (" << kXyzValueCountV1 << "): [";
    for (std::size_t i = 0; i < kXyzValueCountV1; ++i) std::cout << msg.xyz[i] << (i + 1 < kXyzValueCountV1 ? ", " : "]\n");
    std::cout << "wxyz (" << kQuaternionValueCountV1 << "): [";
    for (std::size_t i = 0; i < kQuaternionValueCountV1; ++i) std::cout << msg.wxyz[i] << (i + 1 < kQuaternionValueCountV1 ? ", " : "]\n");
    const std::size_t finger_count = sizeof(msg.fingers) / sizeof(msg.fingers[0]);
    std::cout << "fingers (" << finger_count << "): [";
    for (std::size_t i = 0; i < finger_count; ++i) std::cout << msg.fingers[i] << (i + 1 < finger_count ? ", " : "]\n");
}

void PrintMocapFrame(const MocapUE_MsgV2& msg) {
    std::cout << "======= Mocap 23-Point V2 Frame Received =======" << std::endl;
    std::cout << "fps: " << msg.fps << std::endl;
    std::cout << "timestamp: " << msg.timestamp << std::endl;
    std::cout << "bone_version: " << std::string(msg.bone_version, strnlen(msg.bone_version, sizeof(msg.bone_version))) << std::endl;
    std::cout << "xyz (" << kXyzValueCountV2 << "): [";
    for (std::size_t i = 0; i < kXyzValueCountV2; ++i) std::cout << msg.xyz[i] << (i + 1 < kXyzValueCountV2 ? ", " : "]\n");
    std::cout << "wxyz (" << kQuaternionValueCountV2 << "): [";
    for (std::size_t i = 0; i < kQuaternionValueCountV2; ++i) std::cout << msg.wxyz[i] << (i + 1 < kQuaternionValueCountV2 ? ", " : "]\n");
}

float QuaternionYawDegrees(float w, float x, float y, float z) {
    const double norm = std::sqrt(static_cast<double>(w) * w + static_cast<double>(x) * x + static_cast<double>(y) * y + static_cast<double>(z) * z);
    if (norm <= 1.0e-12) return 0.0f;
    w = static_cast<float>(w / norm);
    x = static_cast<float>(x / norm);
    y = static_cast<float>(y / norm);
    z = static_cast<float>(z / norm);
    const float sin_yaw = 2.0f * (w * z + x * y);
    const float cos_yaw = 1.0f - 2.0f * (y * y + z * z);
    constexpr float kRadiansToDegrees = 57.29577951308232f;
    return std::atan2(sin_yaw, cos_yaw) * kRadiansToDegrees;
}

class MocapWebViewer {
public:
    MocapWebViewer(FrameStore* store, bool start_with_axes, std::string topic_name)
        : store_(store), start_with_axes_(start_with_axes), topic_name_(std::move(topic_name)) {}

    ~MocapWebViewer() { Stop(); }

    bool Start(const std::string& bind_ip, uint16_t port) {
        if (listen_fd_ >= 0) return true;

        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_port = htons(port);
        if (::inet_pton(AF_INET, bind_ip.c_str(), &address.sin_addr) != 1) {
            FRC_ERROR("[WebViewer] Invalid IPv4 address: " << bind_ip);
            return false;
        }

        const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
        if (fd < 0) {
            FRC_ERROR("[WebViewer] socket() failed: " << std::strerror(errno));
            return false;
        }

        int reuse = 1;
        ::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
        if (!SetNonBlocking(fd)) {
            FRC_ERROR("[WebViewer] Failed to set non-blocking mode: " << std::strerror(errno));
            ::close(fd);
            return false;
        }
        if (::bind(fd, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) != 0) {
            FRC_ERROR("[WebViewer] bind() failed: " << std::strerror(errno));
            ::close(fd);
            return false;
        }
        if (::listen(fd, 16) != 0) {
            FRC_ERROR("[WebViewer] listen() failed: " << std::strerror(errno));
            ::close(fd);
            return false;
        }

        listen_fd_ = fd;
        bind_ip_ = bind_ip;
        port_ = port;

        FRC_SUCCESS("[WebViewer] Started: " << bind_ip_ << ":" << port_);
        for (const std::string& url : AccessibleUrls()) {
            FRC_HIGHLIGHT("[WebViewer] Open in browser: " << url);
        }
        return true;
    }

    void Stop() {
        for (Client& client : clients_) {
            if (client.fd >= 0) ::close(client.fd);
        }
        clients_.clear();
        if (listen_fd_ >= 0) {
            ::close(listen_fd_);
            listen_fd_ = -1;
        }
    }

    void Poll() {
        if (listen_fd_ < 0) return;
        AcceptPendingConnections();
        ReadClients();
    }

private:
    struct Client {
        int fd = -1;
        std::string buffer;
    };

    static constexpr std::size_t kMaximumRequestBytes = 32 * 1024;

    static bool SetNonBlocking(int fd) {
        const int flags = ::fcntl(fd, F_GETFL, 0);
        return flags >= 0 && ::fcntl(fd, F_SETFL, flags | O_NONBLOCK) == 0;
    }

    std::vector<std::string> AccessibleUrls() const {
        std::vector<std::string> urls;
        auto add = [&](const std::string& ip) {
            const std::string url = "http://" + ip + ":" + std::to_string(port_) + "/";
            if (std::find(urls.begin(), urls.end(), url) == urls.end()) urls.push_back(url);
        };

        if (bind_ip_ == "0.0.0.0") {
            add("127.0.0.1");
            ifaddrs* interfaces = nullptr;
            if (::getifaddrs(&interfaces) == 0) {
                for (ifaddrs* item = interfaces; item; item = item->ifa_next) {
                    if (!item->ifa_addr || item->ifa_addr->sa_family != AF_INET) continue;
                    const auto* sin = reinterpret_cast<const sockaddr_in*>(item->ifa_addr);
                    char ip[INET_ADDRSTRLEN] = {};
                    if (!::inet_ntop(AF_INET, &sin->sin_addr, ip, sizeof(ip))) continue;
                    const std::string value(ip);
                    if (value != "127.0.0.1") add(value);
                }
                ::freeifaddrs(interfaces);
            }
        } else {
            add(bind_ip_);
        }
        if (urls.empty()) add("127.0.0.1");
        return urls;
    }

    void AcceptPendingConnections() {
        while (true) {
            const int fd = ::accept(listen_fd_, nullptr, nullptr);
            if (fd < 0) {
                if (errno == EAGAIN || errno == EWOULDBLOCK) return;
                if (errno == EINTR) continue;
                FRC_WARN("[WebViewer] accept() failed: " << std::strerror(errno));
                return;
            }
            SetNonBlocking(fd);
            clients_.push_back(Client{fd, {}});
        }
    }

    static bool IsRequestComplete(const std::string& buffer) {
        return buffer.find("\r\n\r\n") != std::string::npos;
    }

    void ReadClients() {
        for (std::size_t i = 0; i < clients_.size();) {
            Client& client = clients_[i];
            bool remove = false;

            while (!remove) {
                char chunk[4096];
                const ssize_t count = ::recv(client.fd, chunk, sizeof(chunk), 0);
                if (count > 0) {
                    client.buffer.append(chunk, static_cast<std::size_t>(count));
                    if (client.buffer.size() > kMaximumRequestBytes) {
                        SendText(client.fd, 413, "Payload Too Large", "request too large");
                        remove = true;
                        break;
                    }
                    continue;
                }
                if (count == 0) {
                    remove = true;
                    break;
                }
                if (errno == EINTR) continue;
                if (errno == EAGAIN || errno == EWOULDBLOCK) break;
                remove = true;
                break;
            }

            if (!remove && IsRequestComplete(client.buffer)) {
                HandleRequest(client.fd, client.buffer);
                remove = true;
            }

            if (remove) {
                if (client.fd >= 0) ::close(client.fd);
                clients_.erase(clients_.begin() + static_cast<std::ptrdiff_t>(i));
            } else {
                ++i;
            }
        }
    }

    void HandleRequest(int fd, const std::string& request) {
        const std::size_t line_end = request.find("\r\n");
        if (line_end == std::string::npos) {
            SendText(fd, 400, "Bad Request", "invalid request");
            return;
        }

        std::istringstream first_line(request.substr(0, line_end));
        std::string method;
        std::string target;
        std::string version;
        first_line >> method >> target >> version;

        const std::size_t question = target.find('?');
        const std::string path = target.substr(0, question);

        if (method != "GET") {
            SendText(fd, 405, "Method Not Allowed", "GET required");
            return;
        }
        if (path == "/") {
            SendHtml(fd, WebPageHtml());
            return;
        }
        if (path == "/api/frame") {
            SendJson(fd, BuildFrameJson());
            return;
        }
        if (path == "/api/ping") {
            SendJson(fd, "{\"ok\":true}");
            return;
        }
        if (path == "/favicon.ico") {
            SendResponse(fd, 204, "No Content", "text/plain", "");
            return;
        }
        SendText(fd, 404, "Not Found", "not found");
    }

    static std::string JsonEscape(const std::string& value) {
        std::ostringstream out;
        for (const unsigned char c : value) {
            switch (c) {
                case '"': out << "\\\""; break;
                case '\\': out << "\\\\"; break;
                case '\b': out << "\\b"; break;
                case '\f': out << "\\f"; break;
                case '\n': out << "\\n"; break;
                case '\r': out << "\\r"; break;
                case '\t': out << "\\t"; break;
                default:
                    if (c < 0x20) out << "\\u" << std::hex << std::setw(4) << std::setfill('0') << static_cast<int>(c) << std::dec << std::setfill(' ');
                    else out << static_cast<char>(c);
                    break;
            }
        }
        return out.str();
    }

    std::string BuildFrameJson() const {
        WebMocapFrame frame{};
        const bool has_frame = store_ && store_->Get(&frame);
        std::ostringstream out;
        out << std::setprecision(9) << "{\"ok\":true,\"hasFrame\":" << (has_frame ? "true" : "false") << ",\"topic\":\"" << JsonEscape(topic_name_) << "\"";

        if (!has_frame) {
            out << ",\"pointCount\":0,\"rootIndex\":0,\"points\":[]}";
            return out.str();
        }

        const std::size_t root_index = frame.root_index < frame.point_count ? frame.root_index : 0;
        const std::size_t root_xyz = root_index * 3;
        const std::size_t root_wxyz = root_index * 4;
        const float root_yaw_degrees = QuaternionYawDegrees(frame.wxyz[root_wxyz], frame.wxyz[root_wxyz + 1], frame.wxyz[root_wxyz + 2], frame.wxyz[root_wxyz + 3]);

        out << ",\"version\":\"" << JsonEscape(frame.message_version) << "\""
            << ",\"boneVersion\":\"" << JsonEscape(frame.bone_version) << "\""
            << ",\"fps\":" << frame.fps
            << ",\"timestamp\":" << frame.timestamp
            << ",\"pointCount\":" << frame.point_count
            << ",\"rootIndex\":" << root_index
            << ",\"root\":{\"x\":" << frame.xyz[root_xyz] << ",\"y\":" << frame.xyz[root_xyz + 1] << ",\"z\":" << frame.xyz[root_xyz + 2] << ",\"yawDeg\":" << root_yaw_degrees << "}"
            << ",\"points\":[";

        for (std::size_t joint = 0; joint < frame.point_count; ++joint) {
            if (joint) out << ',';
            const std::size_t xyz = joint * 3;
            const std::size_t wxyz = joint * 4;
            out << "{\"index\":" << joint
                << ",\"x\":" << frame.xyz[xyz]
                << ",\"y\":" << frame.xyz[xyz + 1]
                << ",\"z\":" << frame.xyz[xyz + 2]
                << ",\"w\":" << frame.wxyz[wxyz]
                << ",\"qx\":" << frame.wxyz[wxyz + 1]
                << ",\"qy\":" << frame.wxyz[wxyz + 2]
                << ",\"qz\":" << frame.wxyz[wxyz + 3] << "}";
        }
        out << "]}";
        return out.str();
    }

    static void SendJson(int fd, const std::string& json) {
        SendResponse(fd, 200, "OK", "application/json; charset=utf-8", json);
    }

    static void SendHtml(int fd, const std::string& html) {
        SendResponse(fd, 200, "OK", "text/html; charset=utf-8", html);
    }

    static void SendText(
        int fd, int status, const std::string& reason, const std::string& body) {
        SendResponse(fd, status, reason, "text/plain; charset=utf-8", body);
    }

    static void SendResponse(
        int fd,
        int status,
        const std::string& reason,
        const std::string& content_type,
        const std::string& body) {
        std::ostringstream header;
        header << "HTTP/1.1 " << status << ' ' << reason << "\r\n"
               << "Content-Type: " << content_type << "\r\n"
               << "Content-Length: " << body.size() << "\r\n"
               << "Cache-Control: no-store\r\n"
               << "X-Content-Type-Options: nosniff\r\n"
               << "X-Frame-Options: DENY\r\n"
               << "Content-Security-Policy: default-src 'self'; "
                  "script-src 'unsafe-inline'; style-src 'unsafe-inline'; "
                  "connect-src 'self'\r\n"
               << "Connection: close\r\n\r\n";

        const std::string response = header.str() + body;
        std::size_t sent = 0;
        while (sent < response.size()) {
            const ssize_t count = ::send(
                fd, response.data() + sent, response.size() - sent, MSG_NOSIGNAL);
            if (count > 0) {
                sent += static_cast<std::size_t>(count);
                continue;
            }
            if (count < 0 && errno == EINTR) continue;
            break;
        }
    }

    std::string WebPageHtml() const {
        std::string html = R"HTML(
<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<meta name="theme-color" content="#0b1220">
<title>Mocap Web Visualizer</title>
<style>
:root{color-scheme:dark;--bg:#0b1220;--panel:#111827;--card:#172033;--line:#2b3951;--text:#f8fafc;--muted:#94a3b8;--ok:#22c55e}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
body{margin:0;background:var(--bg);color:var(--text);font-family:system-ui,-apple-system,"Segoe UI",sans-serif}
main{width:min(1180px,100%);margin:auto;padding:16px;display:grid;gap:14px}
header,.viewer-head{display:flex;align-items:center;justify-content:space-between;gap:12px;flex-wrap:wrap}
h1{font-size:22px;margin:0}.sub{font-size:13px;color:var(--muted)}
.badge{padding:6px 10px;border-radius:999px;background:#3f1720;color:#fecaca;font-size:13px}
.panel{background:var(--panel);border:1px solid var(--line);border-radius:16px;padding:14px}
.stats{display:grid;grid-template-columns:repeat(4,minmax(0,1fr));gap:10px}
.stat{background:var(--card);padding:10px;border-radius:12px;min-width:0}.stat small{display:block;color:var(--muted);margin-bottom:4px}.stat strong{display:block;overflow:hidden;text-overflow:ellipsis;white-space:nowrap}
button{border:1px solid var(--line);background:var(--card);color:var(--text);border-radius:10px;padding:10px 14px;font-weight:650;cursor:pointer}
#poseCanvas{display:block;width:100%;height:680px;background:#080d18;border:1px solid var(--line);border-radius:12px;touch-action:none;cursor:grab}
#poseCanvas:active{cursor:grabbing}
@media(max-width:760px){.stats{grid-template-columns:repeat(2,minmax(0,1fr))}.stat.topic{grid-column:span 2}#poseCanvas{height:480px}}
</style>
</head>
<body>
<main>
<header>
  <div><h1>Mocap Live Pose</h1><div class="sub">15-point V1/V2 and 23-point V2 · Pure HTML / CSS / JavaScript Canvas</div></div>
  <div id="connection" class="badge">Connecting...</div>
</header>

<section class="panel stats">
  <div class="stat"><small>FPS</small><strong id="fps">-</strong></div>
  <div class="stat"><small>Timestamp</small><strong id="timestamp">-</strong></div>
  <div class="stat"><small>Point Count</small><strong id="count">0</strong></div>
  <div class="stat"><small>Message Version</small><strong id="version">-</strong></div>
  <div class="stat"><small>Root X</small><strong id="rootX">-</strong></div>
  <div class="stat"><small>Root Y</small><strong id="rootY">-</strong></div>
  <div class="stat"><small>Root Z</small><strong id="rootZ">-</strong></div>
  <div class="stat"><small>Root Yaw</small><strong id="rootYaw">-</strong></div>
  <div class="stat"><small>Topic</small><strong id="topic">-</strong></div>
</section>

<section class="panel">
  <div class="viewer-head">
    <div><strong>Live Pose</strong><div class="sub">Fixed world coordinates: X/Y=-3..3, Z=0..1.5, grid spacing 0.3 · click a red dot to show/hide raw XYZ · left-drag to rotate · Shift + left-drag to pan · mouse wheel to zoom</div></div>
    <button id="mode" type="button">Switch to Axis Mode</button>
  </div>
  <canvas id="poseCanvas"></canvas>
</section>
</main>

<script>
(() => {
  const $=id=>document.getElementById(id);
  const canvas=$('poseCanvas'),ctx=canvas.getContext('2d'),connection=$('connection');
  let points=[],rootIndex=0,mode=__START_AXES__?1:0,viewYaw=-.72,viewPitch=.48,zoom=2.3,drag=null,polling=false,hitTargets=[];
  let viewCenter={x:0,y:0,z:.75};
  const xyzVisiblePoints=new Set();

  function setConnection(text,ok){connection.textContent=text;connection.style.background=ok?'#14532d':'#3f1720';connection.style.color=ok?'#bbf7d0':'#fecaca'}
  function resize(){const r=canvas.getBoundingClientRect(),dpr=Math.max(1,window.devicePixelRatio||1);const w=Math.max(1,Math.round(r.width*dpr)),h=Math.max(1,Math.round(r.height*dpr));if(canvas.width!==w||canvas.height!==h){canvas.width=w;canvas.height=h}ctx.setTransform(dpr,0,0,dpr,0,0);draw()}
  function quatRotate(p,v){let w=Number(p.w)||0,x=Number(p.qx)||0,y=Number(p.qy)||0,z=Number(p.qz)||0;const n=Math.hypot(w,x,y,z);if(n<1e-9){w=1;x=y=z=0}else{w/=n;x/=n;y/=n;z/=n}const tx=2*(y*v.z-z*v.y),ty=2*(z*v.x-x*v.z),tz=2*(x*v.y-y*v.x);return{x:v.x+w*tx+(y*tz-z*ty),y:v.y+w*ty+(z*tx-x*tz),z:v.z+w*tz+(x*ty-y*tx)}}
  function scene(){const min={x:-3,y:-3,z:0},max={x:3,y:3,z:1.5},center={x:viewCenter.x,y:viewCenter.y,z:viewCenter.z},radius=3.5;return{center,radius,min,max}}
  const GRID_MIN=-3,GRID_MAX=3,GRID_SPAN=GRID_MAX-GRID_MIN,GRID_STEP=.3;
  function wrapGridValue(value){return ((value-GRID_MIN)%GRID_SPAN+GRID_SPAN)%GRID_SPAN+GRID_MIN}
  function toRobotDisplayPoint(p){return {p:{index:p.index,rawX:Number(p.x)||0,rawY:Number(p.y)||0,rawZ:Number(p.z)||0,w:Number(p.w)||0,qx:-(Number(p.qx)||0),qy:Number(p.qy)||0,qz:-(Number(p.qz)||0)},x:Number(p.x)||0,y:-(Number(p.y)||0),z:Number(p.z)||0}}
  function wrappedPoints(source){
    if(!source.length)return[];
    const converted=source.map(toRobotDisplayPoint),safeRootIndex=rootIndex>=0&&rootIndex<converted.length?rootIndex:0,root=converted[safeRootIndex];
    const rootX=root?root.x:0,rootY=root?root.y:0,offsetX=wrapGridValue(rootX)-rootX,offsetY=wrapGridValue(rootY)-rootY;
    return converted.map(item=>({p:item.p,x:item.x+offsetX,y:item.y+offsetY,z:item.z}))
  }
  function projector(w,h,center,radius){const cy=Math.cos(viewYaw),sy=Math.sin(viewYaw),cp=Math.cos(viewPitch),sp=Math.sin(viewPitch),scale=.84*Math.min(w,h)/(2*radius)*zoom;return p=>{const dx=p.x-center.x,dy=p.y-center.y,dz=p.z-center.z,hx=cy*dx-sy*dy,hy=sy*dx+cy*dy,vy=-sp*hy+cp*dz,depth=cp*hy+sp*dz;return{x:w/2+hx*scale,y:h/2-vy*scale,depth}}}
  function line(a,b,color,width=1){ctx.strokeStyle=color;ctx.lineWidth=width;ctx.beginPath();ctx.moveTo(a.x,a.y);ctx.lineTo(b.x,b.y);ctx.stroke()}
  function surface(ps,fill,stroke){ctx.beginPath();ctx.moveTo(ps[0].x,ps[0].y);for(let i=1;i<ps.length;i++)ctx.lineTo(ps[i].x,ps[i].y);ctx.closePath();ctx.fillStyle=fill;ctx.fill();ctx.strokeStyle=stroke;ctx.stroke()}
  function room(project,info){
    const{min,max}=info,x0=min.x,x1=max.x,y0=min.y,y1=max.y,floor=min.z,top=max.z;
    surface([project({x:x0,y:y0,z:floor}),project({x:x1,y:y0,z:floor}),project({x:x1,y:y1,z:floor}),project({x:x0,y:y1,z:floor})],'rgba(30,41,59,.38)','rgba(100,116,139,.34)');
    surface([project({x:x0,y:y1,z:floor}),project({x:x1,y:y1,z:floor}),project({x:x1,y:y1,z:top}),project({x:x0,y:y1,z:top})],'rgba(15,23,42,.30)','rgba(100,116,139,.30)');
    surface([project({x:x0,y:y0,z:floor}),project({x:x0,y:y1,z:floor}),project({x:x0,y:y1,z:top}),project({x:x0,y:y0,z:top})],'rgba(15,23,42,.24)','rgba(100,116,139,.26)');
    for(let x=x0;x<=x1+1e-6;x+=GRID_STEP){line(project({x,y:y0,z:floor}),project({x,y:y1,z:floor}),'rgba(100,116,139,.34)');line(project({x,y:y1,z:floor}),project({x,y:y1,z:top}),'rgba(100,116,139,.28)')}
    for(let y=y0;y<=y1+1e-6;y+=GRID_STEP){line(project({x:x0,y,z:floor}),project({x:x1,y,z:floor}),'rgba(100,116,139,.34)');line(project({x:x0,y,z:floor}),project({x:x0,y,z:top}),'rgba(100,116,139,.23)')}
    for(let z=floor;z<=top+1e-6;z+=GRID_STEP){line(project({x:x0,y:y1,z}),project({x:x1,y:y1,z}),'rgba(100,116,139,.28)');line(project({x:x0,y:y0,z}),project({x:x0,y:y1,z}),'rgba(100,116,139,.23)')}
  }
  function draw(){
    const r=canvas.getBoundingClientRect(),w=r.width,h=r.height;if(w<=1||h<=1)return;
    ctx.clearRect(0,0,w,h);ctx.fillStyle='#080d18';ctx.fillRect(0,0,w,h);ctx.fillStyle='#94a3b8';ctx.font='13px system-ui';hitTargets=[];
    if(!points.length){ctx.fillText('Waiting for the first Mocap frame...',18,28);return}
    const info=scene(),project=projector(w,h,info.center,info.radius);room(project,info);const axis=.1,displayPoints=wrappedPoints(points);
    const ordered=displayPoints.map(item=>({p:item.p,x:item.x,y:item.y,z:item.z,s:project({x:item.x,y:item.y,z:item.z})})).sort((a,b)=>a.s.depth-b.s.depth);
    ordered.forEach(({p,x,y,z,s})=>{
      const base={x,y,z};
      if(mode===1){
        [['#ff5b5b',{x:axis,y:0,z:0}],['#51e37b',{x:0,y:axis,z:0}],['#5b9cff',{x:0,y:0,z:axis}]].forEach(([c,v])=>{const a=quatRotate(p,v),e=project({x:base.x+a.x,y:base.y+a.y,z:base.z+a.z});line(s,e,c,2)})
      }else if(xyzVisiblePoints.has(p.index)){
        const label=`${p.rawX.toFixed(3)}, ${p.rawY.toFixed(3)}, ${p.rawZ.toFixed(3)}`;
        ctx.font='10px ui-monospace,SFMono-Regular,Menlo,Consolas,monospace';
        const labelX=s.x+7,labelY=s.y-7,labelWidth=ctx.measureText(label).width;
        ctx.fillStyle='#f8fafc';ctx.fillText(label,labelX,labelY);
        hitTargets.push({index:p.index,x:s.x,y:s.y,labelLeft:labelX-4,labelRight:labelX+labelWidth+4,labelTop:labelY-13,labelBottom:labelY+5});
      }else{
        ctx.fillStyle='#ff3b3b';ctx.beginPath();ctx.arc(s.x,s.y,5,0,Math.PI*2);ctx.fill();
        hitTargets.push({index:p.index,x:s.x,y:s.y});
      }
    });
    ctx.fillStyle='#94a3b8';ctx.font='12px system-ui';ctx.fillText(mode===0?'Mode: red dots · click: XYZ · drag: rotate · Shift+drag: pan':'Mode: local orientation axes · drag: rotate · Shift+drag: pan',14,h-14)
  }
  function setMode(next){mode=next?1:0;$('mode').textContent=mode?'Switch to Red Dot Mode':'Switch to Axis Mode';draw()}
  $('mode').onclick=()=>setMode(!mode);
  function findClickedPoint(clientX,clientY){
    if(mode!==0)return null;
    const r=canvas.getBoundingClientRect(),x=clientX-r.left,y=clientY-r.top;
    let best=null,bestDistance=Infinity;
    for(const target of hitTargets){
      if(target.labelLeft!==undefined&&x>=target.labelLeft&&x<=target.labelRight&&y>=target.labelTop&&y<=target.labelBottom)return target.index;
      const dx=x-target.x,dy=y-target.y,distance=Math.hypot(dx,dy);
      if(distance<=12&&distance<bestDistance){best=target.index;bestDistance=distance}
    }
    return best;
  }
  canvas.addEventListener('pointerdown',e=>{
    if(e.button!==0)return;
    e.preventDefault();
    drag={
      x:e.clientX,y:e.clientY,
      yaw:viewYaw,pitch:viewPitch,
      center:{x:viewCenter.x,y:viewCenter.y,z:viewCenter.z},
      pan:e.shiftKey,
      moved:false
    };
    canvas.setPointerCapture?.(e.pointerId)
  });
  canvas.addEventListener('pointermove',e=>{
    if(!drag)return;
    const dx=e.clientX-drag.x,dy=e.clientY-drag.y;
    if(!drag.moved&&Math.hypot(dx,dy)>4)drag.moved=true;
    if(!drag.moved)return;

    if(drag.pan){
      const r=canvas.getBoundingClientRect(),info=scene();
      const scale=.84*Math.min(r.width,r.height)/(2*info.radius)*zoom;
      if(scale>1e-9){
        const cy=Math.cos(drag.yaw),sy=Math.sin(drag.yaw),cp=Math.cos(drag.pitch),sp=Math.sin(drag.pitch);
        const right={x:cy,y:-sy,z:0};
        const up={x:-sp*sy,y:-sp*cy,z:cp};
        const horizontal=-dx/scale;
        const vertical=dy/scale;
        viewCenter={
          x:drag.center.x+right.x*horizontal+up.x*vertical,
          y:drag.center.y+right.y*horizontal+up.y*vertical,
          z:drag.center.z+right.z*horizontal+up.z*vertical
        };
      }
    }else{
      viewYaw=drag.yaw-dx*.008;
      viewPitch=Math.max(-1.25,Math.min(1.25,drag.pitch+dy*.008));
    }
    draw()
  });
  const end=e=>{
    if(!drag)return;
    const wasClick=!drag.moved;
    const wasPan=drag.pan;
    if(wasClick&&!wasPan&&e){
      const index=findClickedPoint(e.clientX,e.clientY);
      if(index!==null){
        if(xyzVisiblePoints.has(index))xyzVisiblePoints.delete(index);
        else xyzVisiblePoints.add(index);
        draw()
      }
    }
    drag=null;
    if(e&&canvas.hasPointerCapture?.(e.pointerId))canvas.releasePointerCapture(e.pointerId);
  };
  canvas.addEventListener('pointerup',end);canvas.addEventListener('pointercancel',e=>{drag=null;if(e&&canvas.hasPointerCapture?.(e.pointerId))canvas.releasePointerCapture(e.pointerId)});canvas.addEventListener('lostpointercapture',()=>drag=null);
  canvas.addEventListener('wheel',e=>{e.preventDefault();zoom=Math.max(.35,Math.min(10,zoom*Math.exp(-e.deltaY*.001)));draw()},{passive:false});
  window.addEventListener('resize',resize);

  async function refresh(){
    if(polling)return;polling=true;
    try{
      const r=await fetch('/api/frame',{cache:'no-store'}),d=await r.json();
      if(!r.ok||!d.ok)throw new Error('HTTP '+r.status);
      points=Array.isArray(d.points)?d.points:[];rootIndex=Number.isInteger(d.rootIndex)?d.rootIndex:0;
      $('fps').textContent=d.hasFrame?Number(d.fps||0).toFixed(2):'-';
      $('timestamp').textContent=d.hasFrame?String(d.timestamp):'-';
      $('count').textContent=String(points.length);
      $('version').textContent=d.version||'-';
      $('topic').textContent=d.topic||'-';$('topic').title=d.topic||'';
      $('rootX').textContent=d.hasFrame&&d.root?Number(d.root.x).toFixed(3):'-';
      $('rootY').textContent=d.hasFrame&&d.root?Number(d.root.y).toFixed(3):'-';
      $('rootZ').textContent=d.hasFrame&&d.root?Number(d.root.z).toFixed(3):'-';
      $('rootYaw').textContent=d.hasFrame&&d.root?`${Number(d.root.yawDeg).toFixed(2)} deg`:'-';
      setConnection(d.hasFrame?'Connected':'Waiting for Data',true);draw()
    }catch(e){setConnection('Connection Failed',false)}
    finally{polling=false}
  }
  setMode(mode);resize();refresh();setInterval(refresh,33);
})();
</script>
</body>
</html>
)HTML";
        const std::string marker = "__START_AXES__";
        const std::size_t pos = html.find(marker);
        if (pos != std::string::npos) {
            html.replace(pos, marker.size(), start_with_axes_ ? "true" : "false");
        }
        return html;
    }

    FrameStore* store_ = nullptr;
    bool start_with_axes_ = false;
    std::string topic_name_;
    int listen_fd_ = -1;
    std::string bind_ip_;
    uint16_t port_ = 0;
    std::vector<Client> clients_;
};

}  // namespace

int main(int argc, char** argv) {
    std::signal(SIGINT, HandleSignal);
    std::signal(SIGTERM, HandleSignal);
    std::signal(SIGPIPE, SIG_IGN);

    ProgramOptions opts;
    const std::string exec_name = tools::getExecFileName(argv);
    cxxopts::Options options( exec_name, "Subscribe Mocap Data and expose a pure Web/JavaScript visualizer");
    tools::addCommonRobotOptions(options);
    options.add_options("Web visualization")
        ("web-bind", "Web server bind IPv4 address", cxxopts::value<std::string>()->default_value("0.0.0.0"))
        ("web-port", "Web server TCP port", cxxopts::value<int>()->default_value("8081"))
        ("visualize", "Compatibility option; Web visualization is always enabled", cxxopts::value<bool>()->default_value("false")->implicit_value("true"))
        ("mocap_msg_type", "Mocap message version, as msgV1_15, msgV2_15, msgV2_23.", cxxopts::value<std::string>()->default_value("msgV1_15"))
        ("visualize-axes", "Start Web visualization in orientation-axis mode", cxxopts::value<bool>()->default_value("false")->implicit_value("true"))
        ("print-frames", "Also print every received frame to stdout", cxxopts::value<bool>()->default_value("false")->implicit_value("true"));

    const auto result = options.parse(argc, argv);
    if (tools::handleCommonCliFlow(result, options)) return 0;
    if (!tools::getCommonOpts(opts, result)) return -1;

    const std::string web_bind = result["web-bind"].as<std::string>();
    const int web_port = result["web-port"].as<int>();
    const bool start_with_axes = result["visualize-axes"].as<bool>();
    const bool print_frames = result["print-frames"].as<bool>();
    const std::string mocap_msg_type = result["mocap_msg_type"].as<std::string>();

    if (web_port <= 0 || web_port > 65535) {
        FRC_CRITICAL("--web-port must be in 1-65535; current value = " << web_port);
        return -1;
    }
    in_addr parsed{};
    if (::inet_pton(AF_INET, web_bind.c_str(), &parsed) != 1) {
        FRC_CRITICAL("--web-bind is not a valid IPv4 address: " << web_bind);
        return -1;
    }

    config = tools::loadConfig(opts.config_name);
    if (!config) {
        FRC_CRITICAL("Failed to load config: " << opts.config_name);
        return -1;
    }
    tools::adjustConfigByOpts(config, opts);

    const std::string topic_name = config->mocap_local_topic;
    FrameStore store;
    MocapWebViewer viewer(&store, start_with_axes, topic_name);
    if (!viewer.Start(web_bind, static_cast<uint16_t>(web_port))) return -1;

    std::thread subscriber_thread;

    if (mocap_msg_type == "msgV1_15") {
        subscriber_thread = std::thread([&]() {
            MocapMsgSubscriber subscriber(config, true, false, false);
            while (g_running.load()) {
                const MocapUE_Msg msg = subscriber.subscribe15Points();
                if (!g_running.load()) break;
                store.Set(msg, "msgV1_15");
                if (print_frames) PrintMocapFrame(msg);
                dds_sleepfor(DDS_MSECS(20));
            }
        });
    } else if (mocap_msg_type == "msgV2_15") {
        subscriber_thread = std::thread([&]() {
            MocapMsgSubscriber subscriber(config, true, false, false, false, "v2");
            while (g_running.load()) {
                const MocapUE_Msg msg = subscriber.subscribe15Points();
                if (!g_running.load()) break;
                store.Set(msg, "msgV2_15");
                if (print_frames) PrintMocapFrame(msg);
                dds_sleepfor(DDS_MSECS(20));
            }
        });
    } else if (mocap_msg_type == "msgV2_23") {
        subscriber_thread = std::thread([&]() {
            MocapMsgSubscriber subscriber(config, true, false, false, false, "v2", "Cyborg23v1");
            while (g_running.load()) {
                const MocapUE_MsgV2 msg_v2 = subscriber.subscribe23Points();
                if (!g_running.load()) break;
                store.Set(msg_v2, "msgV2_23");
                if (print_frames) PrintMocapFrame(msg_v2);
                dds_sleepfor(DDS_MSECS(20));
            }
        });
    } else {
        FRC_CRITICAL("Unsupported mocap_msg_type: " << mocap_msg_type << "; supported values: msgV1_15, msgV2_15, msgV2_23");
        viewer.Stop();
        return -1;
    }

    while (g_running.load()) {
        viewer.Poll();
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    viewer.Stop();

    // If the subscribe call is blocking, shutdown completes after the next frame arrives.
    if (subscriber_thread.joinable()) subscriber_thread.join();
    return 0;
}