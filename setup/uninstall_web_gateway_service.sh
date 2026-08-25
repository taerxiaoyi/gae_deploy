#!/bin/bash

set -e

source "$(dirname "$0")/utility/path.sh"
SCRIPT_DIR="$(resolve_script_dir)"
source "${SCRIPT_DIR}/utility/log.sh"

SERVICE_NAME="gae-policy-web-gateway"
SERVICE_FILE="/etc/systemd/system/${SERVICE_NAME}.service"

if [ ! -f "$SERVICE_FILE" ]; then
  warn "${SERVICE_NAME}.service is not installed"
  exit 0
fi

sudo systemctl disable --now "${SERVICE_NAME}.service" || true
sudo rm -f "$SERVICE_FILE"
sudo systemctl daemon-reload
sudo systemctl reset-failed "${SERVICE_NAME}.service" 2>/dev/null || true

ok "${SERVICE_NAME}.service uninstalled"

