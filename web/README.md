# 机器人运行控制台

网页由机器人上的 `web_gateway` 提供。带屏幕手柄不需要运行 Web 服务，
只需要与机器人连接到同一个离线局域网，然后用浏览器或者 WebView 打开机器人地址。

## 机器人端

`config/base.yaml` 中的机器人 HTTP 服务只监听本机：

```yaml
enable_http_control: true
```

编译并启动：

```bash
cmake --build build --target web_gateway -j

PANEL_ACCESS_TOKEN="panel-token" \
./build/web_gateway \
    --config g1_eman \
    --bind 0.0.0.0 \
    --port 3000 \
    --robot-host 127.0.0.1 \
    --web_dir web
```

同时正常启动 `g1`。`g1` 提供内部 HTTP，`web_gateway` 提供手柄界面。

## 带屏幕手柄

假设机器人的局域网地址是 `192.168.2.95`，在手柄浏览器中打开：

```text
http://192.168.2.95:3000
```

页面中的 Token 填写 `panel-token`。网页不会直接访问 `8090`。这条链路只需要
手柄和机器人能通过网线、USB 虚拟网卡
或者局域网互相访问，不需要互联网。

## Gateway 对外接口

```text
GET  /panel/ping
GET  /panel/status
GET  /panel/mocap
POST /panel/ready
POST /panel/start
POST /panel/emergency-stop
POST /panel/mocap/source/external
POST /panel/mocap/source/internal
```

动捕画布会兼容下面两种 `points` 格式：

```json
[x, y, z, w, qx, qy, qz]
```

```json
{"x":0,"y":0,"z":0,"w":1,"qx":0,"qy":0,"qz":0}
```
