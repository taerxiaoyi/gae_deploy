#!/bin/bash
# ===== 一键启动 G1 =====

# === 0. 参数处理 ===
PROJECT_NAME=${1:-policy_deploy_guoqing_0929}
BUILD_PATH=~/code/${PROJECT_NAME}/build

echo "📁 当前项目路径: ${BUILD_PATH}"

# === ① 检查当前 Wi-Fi 名称 ===
WIFI_NAME=$(nmcli -t -f active,ssid dev wifi | grep "^yes" | cut -d: -f2)

if [ -z "$WIFI_NAME" ]; then
    echo "⚠️ 当前未连接任何 Wi-Fi 网络。"
    echo "👉 请确认你已连接到正确的网络"
    exit 1
else
    echo "📶 当前连接的 Wi-Fi：$WIFI_NAME"
    echo "⚠️ 请确认发送方与接收方处于同一 Wi-Fi 网络。"
    echo "👉 推荐连接到名为 'test' 的 Wi-Fi。"
    read -p "是否继续运行？(y/n): " confirm
    if [ "$confirm" != "y" ]; then
        echo "❌ 已取消运行。"
        exit 1
    fi
fi

# === ② 设置 CycloneDDS 配置文件路径 ===
export CYCLONEDDS_URI=~/code/cyclonedds.xml

# === ③ 进入构建目录并启动程序 ===
cd "$BUILD_PATH" || { echo "❌ 无法进入构建目录: $BUILD_PATH"; exit 1; }
./subscriber_class -c g1_eman
