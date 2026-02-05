#!/bin/bash
set -e

# ============================================================
# 1. find install dir
# ============================================================

SOURCE="${BASH_SOURCE[0]}"
while [ -h "$SOURCE" ]; do
  DIR="$(cd -P "$(dirname "$SOURCE")" >/dev/null 2>&1 && pwd)"
  SOURCE="$(readlink "$SOURCE")"
  [[ "$SOURCE" != /* ]] && SOURCE="$DIR/$SOURCE"
done

SCRIPT_DIR="$(cd -P "$(dirname "$SOURCE")" >/dev/null 2>&1 && pwd)"
INSTALL_DIR="$SCRIPT_DIR"
UTILITY_DIR="$INSTALL_DIR/utility"
BUILD_PATH="$INSTALL_DIR/bin"

# safety check
if [ ! -d "$UTILITY_DIR" ]; then
  echo "[FATAL] utility directory not found: $UTILITY_DIR"
  err "$UTILITY_DIR $(translation NOT_FOUND)"
  exit 1
fi

# ============================================================
# 2. load utility
# ============================================================

source "$UTILITY_DIR/log.sh"
source "$UTILITY_DIR/lang.sh"
source "$UTILITY_DIR/runtime_conf.sh"

# ============================================================
# 3. parse parameters
# ============================================================

lang=""
interface_name=""

arg1="$1"
arg2="$2"

if [[ "$arg1" == "en" || "$arg1" == "zh" ]]; then
    lang="$arg1"
    interface_name="$arg2"
elif [ -n "$arg1" ]; then
    interface_name="$arg1"
fi

# ============================================================
# 4. load config
# ============================================================

load_runtime_conf "$INSTALL_DIR"

if [ -z "$lang" ]; then
    lang="$LANG_TYPE"
else
    LANG_TYPE="$lang"
fi

load_lang "$INSTALL_DIR" "$LANG_TYPE"

info "$(translation CURRENT_SCRIPT_PATH): $INSTALL_DIR"

SESSION_NAME="g1_session"

# ============================================================
# 5. network interface detect
# ============================================================

CYCLONE_FILE="$INSTALL_DIR/etc/cyclonedds.xml"

if [ -z "$interface_name" ]; then
    interface_name=$(nmcli -t -f DEVICE,TYPE,STATE dev | grep ":wifi:connected" | cut -d: -f1)
else
    if ! ip link show "$interface_name" > /dev/null 2>&1; then
        err "$(translation IFACE_NOT_EXIST): $interface_name"
        exit 1
    fi
    info "$(translation USE_USER_INTERFACE): $interface_name"
fi

while [ -z "$interface_name" ]; do
    info "$(translation NO_WIFI)"
    info "$(translation INPUT_INTERFACE)"
    read -r interface_name

    if [ -z "$interface_name" ]; then
        warn "$(translation IFACE_CANNOT_EMPTY)"
        continue
    fi

    if ! ip link show "$interface_name" > /dev/null 2>&1; then
        warn "$(translation IFACE_NOT_EXIST): $interface_name"
        interface_name=""
    fi
done

info "$(translation USE_INTERFACE): $interface_name"

# ============================================================
# 6. update CycloneDDS config
# ============================================================

tmp_file=$(mktemp)
sed "s/name=\"[^\"]*\"/name=\"$interface_name\"/" "$CYCLONE_FILE" > "$tmp_file" && mv "$tmp_file" "$CYCLONE_FILE"

info "$(translation UPDATE_DDS): $interface_name"

# ============================================================
# 7. exec command
# ============================================================

CMD="export CYCLONEDDS_URI=$CYCLONE_FILE && \
$BUILD_PATH/g1 -c $TASK_NAME -m sim2real --net eth0 -d cuda \
--engine tensorrt --topic_name $TOPIC_TYPE --lang $LANG_TYPE"

# ============================================================
# 8. tmux
# ============================================================

if ! command -v tmux &> /dev/null; then
    err "$(translation TMUX_NOT_INSTALL)"
    exit 1
fi

if tmux has-session -t "$SESSION_NAME" 2>/dev/null; then
    info "$(translation ENTER_EXIST_SESSION): $SESSION_NAME"
    tmux attach -t "$SESSION_NAME"
else
    info "$(translation CREATE_AND_ENTER_SESSION): $SESSION_NAME"
    tmux new-session -s "$SESSION_NAME" "bash -c '
$CMD 2>&1 | while IFS= read -r line; do
    if [[ \$line == *\"H0007\"* ]]; then
        echo -e \"\e[31m[WestLake] 授权密钥未检测到，请插入授权设备。\e[0m\"
        echo -e \"\e[33m[WestLake] 请插上授权密钥后重试（Ctrl+C 退出）。\e[0m\"
        echo -e \"\e[31m[WestLake] License key not detected. Please insert the license device.\e[0m\"
        echo -e \"\e[33m[WestLake] Insert the license key and try again (Ctrl+C to exit).\e[0m\"
    else
        echo \"\$line\"
    fi
done

echo
echo \"程序已退出（状态码 \$?），按回车关闭...\"
echo \"Program has exited (status code \$?). Press Enter to close...\"
read
'"
fi

ok "run_westlake ended"

