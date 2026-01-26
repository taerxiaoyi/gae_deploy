#!/bin/bash

# === 1. auto detetc script path ===
SOURCE="${BASH_SOURCE[0]}"
while [ -h "$SOURCE" ]; do 
  SCRIPT_DIR="$( cd -P "$( dirname "$SOURCE" )" && pwd )"
  SOURCE="$(readlink "$SOURCE")"
  [[ $SOURCE != /* ]] && SOURCE="$SCRIPT_DIR/$SOURCE"
done
SCRIPT_DIR="$( cd -P "$( dirname "$SOURCE" )" && pwd )"
echo "当前脚本路径: $SCRIPT_DIR"

BUILD_PATH="${SCRIPT_DIR}/bin"
SESSION_NAME="g1_session"

# === 2. Runtime config loader (Flat config, zero dependency) ===
RUNTIME_CONF="${SCRIPT_DIR}/etc/runtime.conf"
declare -A RUNTIME
if [ -f "$RUNTIME_CONF" ]; then
    echo "[INFO] Loading runtime config: $RUNTIME_CONF"

    while IFS='=' read -r key value; do
        # Skip empty lines or comments
        [[ -z "$key" || "$key" =~ ^# ]] && continue

        # Trim spaces
        key=$(echo "$key" | xargs)
        value=$(echo "$value" | xargs)

        RUNTIME["$key"]="$value"
    done < "$RUNTIME_CONF"
else
    echo "[WARN] runtime.conf not found, using defaults"
fi

# === 3. Defaults (safe fallback) ===
TASK_NAME="${RUNTIME[TASK]:-g1_stable_mocap}"
TOPIC_TYPE="${RUNTIME[TOPIC_TYPE]:-rt}"

lang="zh"
interface_name=""

arg1="$1"
arg2="$2"

if [[ "$arg1" == "en" || "$arg1" == "zh" ]]; then
    lang="$arg1"
    interface_name="$arg2"
elif [ -n "$arg1" ]; then
    interface_name="$arg1"
fi

# === 4. auto detect or input network interface name ===
CYCLONE_FILE="${SCRIPT_DIR}/etc/cyclonedds.xml"

if [ -z "$interface_name" ]; then
    interface_name=$(nmcli -t -f DEVICE,TYPE,STATE dev \
                    | grep ":wifi:connected" \
                    | cut -d: -f1)
else
    if ! ip link show "$interface_name" > /dev/null 2>&1; then
        echo "输入的网卡 '$interface_name' 不存在"
        exit 1
    fi
    echo "使用用户指定网络接口: $interface_name"
fi

# if cannot find wifi network name, let user input
while [ -z "$interface_name" ]; do
    echo "未检测到正在使用的 Wi-Fi 网卡。"
    echo -n "请输入可用的网卡名称(例如 wlan0 / wlp4s0 / eth0): "
    read interface_name

    # 若用户未输入则继续询问
    if [ -z "$interface_name" ]; then
        echo "网卡名称不能为空。"
        interface_name=""
        continue
    fi

    # detect if exist
    if ! ip link show "$interface_name" > /dev/null 2>&1; then
        echo "输入的网卡 '$interface_name' 不存在"
        exit 1
    fi
done

echo "使用网卡接口: $interface_name"

# replace the network interface name
tmp_file=$(mktemp)
sed "s/name=\"[^\"]*\"/name=\"$interface_name\"/" "$CYCLONE_FILE" > "$tmp_file" && mv "$tmp_file" "$CYCLONE_FILE"

if [ $? -eq 0 ]; then
    echo "已更新 CycloneDDS 文件接口为: $interface_name"
else
    echo "修改 CycloneDDS 文件失败。"
    exit 1
fi

# === 5.tmux ===
CMD="export CYCLONEDDS_URI=${SCRIPT_DIR}/etc/cyclonedds.xml && \
${BUILD_PATH}/g1 -c ${TASK_NAME} -m sim2real --net eth0 -d cuda --engine tensorrt --topic_name ${TOPIC_TYPE} --lang ${lang}"

# === 1). detect if tmux installed ===
if ! command -v tmux &> /dev/null; then
    echo "tmux 未安装，请执行: sudo apt install tmux"
    exit 1
fi

# === 2). start policy ===
if tmux has-session -t $SESSION_NAME 2>/dev/null; then
    echo "进入已有会话: $SESSION_NAME"
    tmux attach -t $SESSION_NAME
else
    echo "启动并进入新的 tmux 会话: $SESSION_NAME"
    tmux new-session -s $SESSION_NAME "bash -c '
$CMD 2>&1 | while IFS= read -r line; do
    if [[ \$line == *\"H0007\"* ]]; then
        echo -e \"\e[31m[WestLake] 授权密钥未检测到，请插入授权设备。\e[0m\"
	echo -e \"\e[33m[WestLake] 请插上授权密钥后重试（按 Ctrl+C 退出当前程序）。\e[0m\"
    else
        echo \"\$line\"
    fi
done

echo
echo \"程序已退出（状态码 \$?），按回车关闭...\"
read
'"
fi

echo "run程序已结束"

