#!/bin/bash
# Policy deploy init setup script (for Jetson) By WestLake Robotics

set -e 

# get the source dir
source "$(dirname "$0")/utility/path.sh"; 
SCRIPT_DIR="$(resolve_script_dir)"; BUILD_PATH="${SCRIPT_DIR}/bin"; UTILITY_DIR="${SCRIPT_DIR}/utility"
source "${UTILITY_DIR}/log.sh" 
source "${UTILITY_DIR}/lang.sh"; 
source "${UTILITY_DIR}/runtime_conf.sh"; 
load_runtime_conf "$SCRIPT_DIR"
load_lang "$SCRIPT_DIR" "$LANG_TYPE"
info "$(translation CURRENT_SCRIPT_PATH): $SCRIPT_DIR"

# Set Robot ID 
CLI_ROBOT_ID="$1"
if [[ -n "$CLI_ROBOT_ID" ]]; then
  if ! [[ "$CLI_ROBOT_ID" =~ ^[0-9]+$ ]]; then
    err "$(translation ROBOT_ID_ERROR): $CLI_ROBOT_ID"
    exit 1 
  fi
fi

# install entryption rule
install_hasp_rule() {
  local RULE_FILE="${SCRIPT_DIR}/etc/80-hasp.rules"
  if [ ! -f "$RULE_FILE" ]; then
    err "$RULE_FILE $(translation NOT_FOUND)"
    exit 1
  fi
  sudo cp "$RULE_FILE" /etc/udev/rules.d/
  sudo udevadm control --reload-rules && sudo udevadm trigger
  info "$(translation INSTALL_HASP_RULES)"
}

# register exec files
install_exec_links() {
  local BIN_DIR="/usr/local/bin"
  local SRC_DIR="$(pwd)"

  for exe in test_connection* run_westlake*; do
    if [ -f "$exe" ]; then
      sudo chmod +x "$exe"
      local link_name="${exe%.*}"
      local target_path="$BIN_DIR/$link_name"

      # check if already exist
      if [ -e "$target_path" ]; then
        warn "$target_path $(translation ALREADY_EXISTS)"
        read -p "$(translation CONTIRM_OVERRIDE) [y/n]: " confirm
        confirm=${confirm,,}  
        if [[ "$confirm" != "y" && "$confirm" != "yes" ]]; then
          info "$(translation SKIP) $link_name"
          continue
        fi
      fi

      sudo ln -sf "$SRC_DIR/$exe" "$target_path"
      info "$(translation LINK) $exe -> $target_path"
    fi
  done
}

# install tmux
install_tmux() {
  if command -v tmux >/dev/null 2>&1; then
    return
  fi
  UBUNTU_VERSION=$(lsb_release -rs)
  UBUNTU_MAJOR_VERSION=${UBUNTU_VERSION%%.*}
  DEB_FILE=""
  if [[ "$UBUNTU_MAJOR_VERSION" == "20" ]]; then
    local DEB_FILE="${SCRIPT_DIR}/etc/tmux/tmux_3.0a-2ubuntu0.4_arm64.deb"
  elif [[ "$UBUNTU_MAJOR_VERSION" == "22" ]]; then
    local DEB_FILE="${SCRIPT_DIR}/etc/tmux/tmux_3.2a-4ubuntu0.2_arm64.deb"
  elif [[ "$UBUNTU_MAJOR_VERSION" == "24" ]]; then
    local DEB_FILE="${SCRIPT_DIR}/etc/tmux/tmux_3.4-1ubuntu0.1_arm64.deb"
  else
    err "$(translation UNSUPPORT_TMUX_UBUNTU_VERSION): $UBUNTU_VERSION"
    return
  fi
  if [[ ! -f "$DEB_FILE" ]]; then
    err "$DEB_FILE $(translation NOT_FOUND)"
    return
  fi
  sudo dpkg -i "$DEB_FILE"
  # echo "Fixing dependencies..."
  # sudo apt -f install -y
  info "$(translation TMUX_INSTALL_FINISHED)"
}

# create switch_model systemd service
install_switch_model_service() {
  local SERVICE_NAME="switch_model"
  local SERVICE_FILE="/etc/systemd/system/$SERVICE_NAME.service"
  local RUN_MODEL_PATH="${SCRIPT_DIR}/bin/switch_model"
  local DDS_CFG_PATH="$SCRIPT_DIR/etc/cyclonedds_webctrl.xml"

  if [ ! -f "$RUN_MODEL_PATH" ]; then
    return 0
  fi

  # check if exist cyclonedds_webctrl.xml
  if [ ! -f "$DDS_CFG_PATH" ]; then
    err "$DDS_CFG_PATH $(translation NOT_FOUND)"
    return 1
  fi

  info "$(translation CREATE_SERVICE)"
  sudo tee "$SERVICE_FILE" > /dev/null <<EOF
[Unit]
Description=WestLake $SERVICE_NAME Service
After=network-online.target
Wants=network-online.target

[Service]
Type=simple
ExecStart=/bin/bash -lc 'export LD_LIBRARY_PATH=$LD_LIBRARY_PATH && exec $RUN_MODEL_PATH -c publish/${TASK_NAME} --mode sim2real --net eth0 -d cuda --engine tensorrt --hands_type box --topic_name ${TOPIC_TYPE} --lang en --webctrl --enable_zero_torque --gimbal'
Restart=always
RestartSec=2
WorkingDirectory=$SCRIPT_DIR
User=$USER
Environment=CYCLONEDDS_URI=$DDS_CFG_PATH
StandardOutput=journal
StandardError=journal

[Install]
WantedBy=multi-user.target
EOF

  sudo systemctl daemon-reload
  sudo systemctl enable "$SERVICE_NAME"
  sudo systemctl restart "$SERVICE_NAME"
  info "$SERVICE_NAME $(translation START_SERVICE)"
  info "$(translation CHECK_SERVICE_LOG): journalctl -u $SERVICE_NAME -f"
}

# Set robot id
set_robot_id() {
  local YAML_FILE="${SCRIPT_DIR}/share/policy_deploy/config/base.yaml"

  if [ -z "$CLI_ROBOT_ID" ]; then
    return 0
  fi

  if [ ! -f "$YAML_FILE" ]; then
    err "base.yaml $(translation NOT_FOUND)"
    return 1
  fi

  sed -i "s/^robot_id:[[:space:]]*.*/robot_id: ${CLI_ROBOT_ID}/" "$YAML_FILE"
  info "$(translation ROBOT_ID_OVERRIDE) $CLI_ROBOT_ID"
}

install_hasp_rule
install_exec_links
install_tmux
install_switch_model_service
set_robot_id

