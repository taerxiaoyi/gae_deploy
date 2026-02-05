#!/bin/bash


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


# === Check Current WIFI name ===
WIFI_NAME=$(LANG=en nmcli -t -f active,ssid dev wifi | grep "^yes" | cut -d: -f2)

if [ -z "$WIFI_NAME" ]; then
    info "$(translation NO_WIFI_CONNECTED)"
else
    info "$(translation CURRENT_WIFI): $WIFI_NAME"
    info "$(translation CHECK_SEND_AND_RECEIVER_INTERNET)"
    read -p "$(translation CONFIRM_CONTINUE): " confirm
    if [ "$confirm" != "y" ]; then
        info "$(translation CANCELLED): $WIFI_NAME"
        exit 1
    fi
fi

# === Set CycloneDDS config file path ===
export CYCLONEDDS_URI=${SCRIPT_DIR}/etc/cyclonedds.xml

# === exec ===
EXEC_PATH="$BUILD_PATH/subscriber_MocapUEMsg"
if [ ! -f "$EXEC_PATH" ]; then
    info "$(translation CANNOT_FIND_EXEC_FILE): $EXEC_PATH"
    exit 1
fi
"$EXEC_PATH" -c ${TASK_NAME} --lang ${lang}

