#!/bin/bash

set -e

source "$(dirname "$0")/utility/path.sh"
SCRIPT_DIR="$(resolve_script_dir)"
source "${SCRIPT_DIR}/utility/log.sh"

SERVICE_NAME="gae-policy-web-gateway"
SERVICE_FILE="/etc/systemd/system/${SERVICE_NAME}.service"
CONFIG_NAME="${1:-o1_low_level_gae}"
SERVICE_USER="${SUDO_USER:-${USER}}"

SOURCE_ROOT="$(cd "${SCRIPT_DIR}/.." >/dev/null 2>&1 && pwd)"
if [ -x "${SCRIPT_DIR}/bin/web_gateway" ]; then
  RUN_PATH="${SCRIPT_DIR}/bin/web_gateway"
  WORK_DIR="${SCRIPT_DIR}/share/policy_deploy"
  LIB_DIR="${SCRIPT_DIR}/lib"
else
  err "web_gateway was not found in the install bin/ directory"
  exit 1
fi

if [[ ! "$CONFIG_NAME" =~ ^[a-zA-Z0-9_/-]+$ ]] || [[ "$CONFIG_NAME" == *".."* ]] || [[ "$CONFIG_NAME" == /* ]]; then
  err "Invalid config name: $CONFIG_NAME"
  exit 1
fi

if [ ! -x "$RUN_PATH" ]; then
  err "Executable not found: $RUN_PATH"
  exit 1
fi

if [ ! -f "${WORK_DIR}/config/${CONFIG_NAME}.yaml" ]; then
  err "Config not found: ${WORK_DIR}/config/${CONFIG_NAME}.yaml"
  exit 1
fi

if [ ! -d "${WORK_DIR}/web" ]; then
  err "Web directory not found: ${WORK_DIR}/web"
  exit 1
fi

info "Creating ${SERVICE_NAME}.service"
sudo tee "$SERVICE_FILE" > /dev/null <<EOF
[Unit]
Description=WestLake Policy Web Gateway Service
After=network.target

[Service]
Type=simple
User=$SERVICE_USER
WorkingDirectory=$WORK_DIR
Environment=LD_LIBRARY_PATH=$LIB_DIR
ExecStart=/bin/bash -lc 'export LD_LIBRARY_PATH=$LD_LIBRARY_PATH && exec $RUN_PATH -c $CONFIG_NAME'
Restart=always
RestartSec=2
KillSignal=SIGTERM
StandardOutput=journal
StandardError=journal

[Install]
WantedBy=multi-user.target
EOF

sudo systemctl daemon-reload
sudo systemctl enable "${SERVICE_NAME}.service"
sudo systemctl restart "${SERVICE_NAME}.service"

ok "${SERVICE_NAME}.service installed and started"
warn "The robot GAE process must enable its internal HTTP service with --enable_http_control"
info "Status: systemctl status ${SERVICE_NAME}.service"
info "Logs: journalctl -u ${SERVICE_NAME}.service -f"

