#!/bin/bash

set -e

# get the source dir
source "$(dirname "$0")/utility/path.sh"; 
SCRIPT_DIR="$(resolve_script_dir)"; BUILD_PATH="${SCRIPT_DIR}/bin"; UTILITY_DIR="${SCRIPT_DIR}/utility"
source "${UTILITY_DIR}/log.sh" 
source "${UTILITY_DIR}/lang.sh"; 
source "${UTILITY_DIR}/runtime_conf.sh"; 
load_runtime_conf "$SCRIPT_DIR"
load_lang "$SCRIPT_DIR" "$LANG_TYPE"

# === remove HASP udev  ===
remove_hasp_rule() {
  local RULE_PATH="/etc/udev/rules.d/80-hasp.rules"
  if [ -f "$RULE_PATH" ]; then
    info "$(translation REMOVEING_HASP_RULE)"
    sudo rm -f "$RULE_PATH"
    sudo udevadm control --reload-rules && sudo udevadm trigger
    ok "$(translation REMOVE_HASP_RULE)"
  fi
}

# === delete executable file ===
remove_exec_links() {
  local BIN_DIR="/usr/local/bin"
  for exe in test_connection* run_westlake*; do
    local link_name="${exe%.*}"
    local target="$BIN_DIR/$link_name"
    if [ -L "$target" ]; then
      info "$(translation REMOVEING_LINK) $target ..."
      sudo rm -f "$target"
      ok "$(translation REMOVE_LINK) $target"
    fi
  done
}

# === stop and delete switch_model systemd service ===
remove_switch_model_service() {
  local SERVICE_NAME="switch_model"
  local SERVICE_FILE="/etc/systemd/system/$SERVICE_NAME.service"

  if [ -f "$SERVICE_FILE" ]; then
    info "$(translation STOP_SERVICE) $SERVICE_NAME"
    sudo systemctl stop "$SERVICE_NAME" || true
    sudo systemctl disable "$SERVICE_NAME" || true
    sudo rm -f "$SERVICE_FILE"
    sudo systemctl daemon-reload
    ok "$SERVICE_NAME $(translation UNINSTALL_SERVICE)"
  fi
}

info "==================== $(translation UNINSTALL_START) ===================="
remove_hasp_rule
remove_exec_links
remove_switch_model_service
ok "==================== $(translation UNINSTALL_END) ===================="
