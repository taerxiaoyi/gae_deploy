#!/bin/bash

set -e

source "$(dirname "$0")/utility/path.sh"
SCRIPT_DIR="$(resolve_script_dir)"
source "${SCRIPT_DIR}/utility/log.sh"

SERVICE_NAME="gae-policy-local-mocap"
SERVICE_FILE="/etc/systemd/system/${SERVICE_NAME}.service"
CONFIG_NAME="${1:-o1_low_level_gae}"
MOCAP_MSG_TYPE="${2:-msgV1_15}"
WIRED_INTERFACE="${3:-}"
SERVICE_USER="${SUDO_USER:-${USER}}"

detect_wired_interface() {
  local device
  local device_type
  local device_state
  local interface_path
  local interface_type
  local interface_state

  if command -v nmcli >/dev/null 2>&1; then
    while IFS=: read -r device device_type device_state; do
      if [ "$device_type" = "ethernet" ] && [ "$device_state" = "connected" ]; then
        echo "$device"
        return
      fi
    done < <(LC_ALL=C nmcli -t -f DEVICE,TYPE,STATE device status)
  fi

  if [ -d /sys/class/net ]; then
    for interface_path in /sys/class/net/*; do
      [ -e "$interface_path/device" ] || continue
      [ -d "$interface_path/wireless" ] && continue
      [ -f "$interface_path/type" ] || continue
      [ -f "$interface_path/operstate" ] || continue

      read -r interface_type < "$interface_path/type"
      read -r interface_state < "$interface_path/operstate"
      if [ "$interface_type" = "1" ] && [ "$interface_state" = "up" ]; then
        echo "${interface_path##*/}"
        return
      fi
    done
  fi
}

SOURCE_ROOT="$(cd "${SCRIPT_DIR}/.." >/dev/null 2>&1 && pwd)"
if [ -x "${SCRIPT_DIR}/bin/publisher_localMocapMsg" ]; then
  RUN_PATH="${SCRIPT_DIR}/bin/publisher_localMocapMsg"
  WORK_DIR="${SCRIPT_DIR}/share/policy_deploy"
  LIB_DIR="${SCRIPT_DIR}/lib"
  DDS_CONFIG="${SCRIPT_DIR}/etc/cyclonedds_local_mocap.xml"
else
  err "publisher_localMocapMsg was not found in the install bin/ or source build/ directory"
  exit 1
fi

if [[ ! "$CONFIG_NAME" =~ ^[a-zA-Z0-9_/-]+$ ]] || [[ "$CONFIG_NAME" == *".."* ]] || [[ "$CONFIG_NAME" == /* ]]; then
  err "Invalid config name: $CONFIG_NAME"
  exit 1
fi

case "$MOCAP_MSG_TYPE" in
  msgV1_15|msgV2_15|msgV2_23) ;;
  *)
    err "Invalid mocap message type: $MOCAP_MSG_TYPE"
    err "Supported values: msgV1_15, msgV2_15, msgV2_23"
    exit 1
    ;;
esac

if [ ! -x "$RUN_PATH" ]; then
  err "Executable not found: $RUN_PATH"
  exit 1
fi

if [ ! -f "${WORK_DIR}/config/${CONFIG_NAME}.yaml" ]; then
  err "Config not found: ${WORK_DIR}/config/${CONFIG_NAME}.yaml"
  exit 1
fi

if [ ! -d "${WORK_DIR}/resources/local_mocap_data" ]; then
  err "Local mocap resources not found: ${WORK_DIR}/resources/local_mocap_data"
  exit 1
fi

if [ -z "$WIRED_INTERFACE" ]; then
  WIRED_INTERFACE="$(detect_wired_interface)"
fi

if [ -z "$WIRED_INTERFACE" ]; then
  err "No connected wired network interface was found"
  err "Specify it manually: $0 $CONFIG_NAME $MOCAP_MSG_TYPE <wired_interface>"
  exit 1
fi

if [[ ! "$WIRED_INTERFACE" =~ ^[a-zA-Z0-9_.:-]+$ ]]; then
  err "Invalid wired network interface: $WIRED_INTERFACE"
  exit 1
fi

if command -v ip >/dev/null 2>&1 && ! ip link show dev "$WIRED_INTERFACE" >/dev/null 2>&1; then
  err "Wired network interface does not exist: $WIRED_INTERFACE"
  exit 1
fi

if [ -d "/sys/class/net/${WIRED_INTERFACE}/wireless" ]; then
  err "The selected interface is wireless: $WIRED_INTERFACE"
  exit 1
fi

info "CycloneDDS Domain: 0"
info "CycloneDDS wired interface: $WIRED_INTERFACE"
sudo tee "$DDS_CONFIG" > /dev/null <<EOF
<?xml version="1.0" encoding="UTF-8" ?>
<CycloneDDS>
<Domain Id="0">
    <General>
        <Interfaces>
            <NetworkInterface name="$WIRED_INTERFACE" priority="default" multicast="default"/>
        </Interfaces>
    </General>
</Domain>
</CycloneDDS>
EOF

info "Creating ${SERVICE_NAME}.service"
sudo tee "$SERVICE_FILE" > /dev/null <<EOF
[Unit]
Description=WestLake GAE Policy Local Mocap Publisher Service
After=network.target
StartLimitIntervalSec=30
StartLimitBurst=5

[Service]
Type=simple
User=$SERVICE_USER
WorkingDirectory=$WORK_DIR
Environment=LD_LIBRARY_PATH=$LIB_DIR
Environment=CYCLONEDDS_URI=$DDS_CONFIG
ExecStart=/bin/bash -lc 'export LD_LIBRARY_PATH=$LD_LIBRARY_PATH && exec $RUN_PATH -c $CONFIG_NAME --mocap_msg_type $MOCAP_MSG_TYPE --terminal-control=false --gamepad-control=true --web-control=true --topic_name rt'
Restart=always
RestartSec=2
KillSignal=SIGTERM
StandardOutput=journal
StandardError=journal

[Install]
WantedBy=multi-user.target
EOF

sudo systemctl daemon-reload
sudo systemctl reset-failed "${SERVICE_NAME}.service" 2>/dev/null || true
sudo systemctl enable "${SERVICE_NAME}.service"
sudo systemctl restart "${SERVICE_NAME}.service"

ok "${SERVICE_NAME}.service installed and started"
info "Status: systemctl status ${SERVICE_NAME}.service"
info "Logs: journalctl -u ${SERVICE_NAME}.service -f"

