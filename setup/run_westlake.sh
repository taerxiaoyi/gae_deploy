#!/bin/bash
# ===== 一键启动 G1 (自动进入 tmux) =====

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
SESSION_NAME="g1_session"

# ===1. 自动检测或指定无线接口 ===
CYCLONE_FILE="${SCRIPT_DIR}/etc/cyclonedds.xml"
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

# ===2. tmux 中执行的命令 ===
CMD="export CYCLONEDDS_URI=${SCRIPT_DIR}/etc/cyclonedds.xml && \
${BUILD_PATH}/g1 -c g1_eman -m sim2real --net eth0 -d cuda --engine tensorrt --topic_name rt"

# 打印当前路径
echo "📁 当前项目路径: ${BUILD_PATH}"

# === 1). 检查 tmux 是否安装 ===
if ! command -v tmux &> /dev/null; then
    echo "❌ tmux 未安装，请执行: sudo apt install tmux"
    exit 1
fi

# === 2). 启动 / 进入 tmux 会话 ===
if tmux has-session -t $SESSION_NAME 2>/dev/null; then
    echo "🔁 进入已有会话: $SESSION_NAME"
    tmux attach -t $SESSION_NAME
else
    echo "🚀 启动并进入新的 tmux 会话: $SESSION_NAME"
    tmux new-session -s $SESSION_NAME "bash -c '
$CMD 2>&1 | while IFS= read -r line; do
    if [[ \$line == *\"H0007\"* ]]; then
        echo -e \"\e[31m[WestLake] 授权密钥未检测到，请插入授权设备。\e[0m\"
    else
        echo \"\$line\"
    fi
done

echo
echo \"👉 程序已退出（状态码 \$?），按回车关闭...\"
read
'"
fi

echo "👉 run程序已结束"

