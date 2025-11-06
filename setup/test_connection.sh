#!/bin/bash
# ===== 一键启动 G1 =====

# === 0. 自动检测源脚本所在路径 ===
SOURCE="${BASH_SOURCE[0]}"
while [ -h "$SOURCE" ]; do # 如果是符号链接
  SCRIPT_DIR="$( cd -P "$( dirname "$SOURCE" )" && pwd )"
  SOURCE="$(readlink "$SOURCE")"
  # 如果链接是相对路径，需要解析相对路径
  [[ $SOURCE != /* ]] && SOURCE="$SCRIPT_DIR/$SOURCE"
done
SCRIPT_DIR="$( cd -P "$( dirname "$SOURCE" )" && pwd )"
echo "📂 当前脚本路径: $SCRIPT_DIR"

BUILD_PATH="${SCRIPT_DIR}/bin"
echo "📁 当前项目路径: ${BUILD_PATH}"

# === 1. 自动检测或指定无线接口 ===
CYCLONE_FILE="${SCRIPT_DIR}/cyclonedds.xml"
interface_name=${1:-$(nmcli -t -f DEVICE,TYPE,STATE dev | grep ":wifi:connected" | cut -d: -f1)}

if [ -z "$interface_name" ]; then
    echo "❌ 没有找到活动的 Wi-Fi 网络接口。请提供一个有效的接口名称作为参数，或确保设备已连接 Wi-Fi。"
    exit 1
fi

echo "🔧 正在将 CycloneDDS 接口修改为: $interface_name"

# 使用安全的 sed 替换接口名
tmp_file=$(mktemp)
sed "s/name=\"[^\"]*\"/name=\"$interface_name\"/" "$CYCLONE_FILE" > "$tmp_file" && mv "$tmp_file" "$CYCLONE_FILE"

if [ $? -eq 0 ]; then
    echo "✅ 已更新 CycloneDDS 文件接口为: $interface_name"
else
    echo "❌ 修改 CycloneDDS 文件失败。"
    exit 1
fi


# ===2. 检查当前 Wi-Fi 名称 ===
WIFI_NAME=$(LANG=en nmcli -t -f active,ssid dev wifi | grep "^yes" | cut -d: -f2)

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

# === 3. 设置 CycloneDDS 配置文件路径 ===
export CYCLONEDDS_URI=${SCRIPT_DIR}/cyclonedds.xml

# === 4.进入构建目录并启动程序 ===
EXEC_PATH="$BUILD_PATH/subscriber_class"
if [ ! -f "$EXEC_PATH" ]; then
    echo "❌ 找不到可执行文件: $EXEC_PATH"
    exit 1
fi
"$EXEC_PATH" -c g1_eman
