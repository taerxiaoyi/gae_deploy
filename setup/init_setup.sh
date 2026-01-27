#!/bin/bash
# ===============================================================
#  初始化部署脚本 (for Jetson / policy_deploy)
#  功能：
#    1. 添加 TensorRT 环境变量
#    2. 安装 HASP 规则文件
#    3. 注册 test_connection 和 run 为系统可执行命令
#    4. 安装tmux（适配不同ubuntu系统）
#    5. 创建 switch_model systemd 服务并启动
# ===============================================================

set -e 


# === CLI robot_id override ===
CLI_ROBOT_ID="$1"

if [[ -n "$CLI_ROBOT_ID" ]]; then
    if ! [[ "$CLI_ROBOT_ID" =~ ^[0-9]+$ ]]; then
        echo "[ERROR] robot_id must be an integer, got: $CLI_ROBOT_ID"
        exit 1
    fi
    echo "[INFO] CLI override robot_id = $CLI_ROBOT_ID"
fi

# === 1. 自动检测源脚本所在路径 ===
SOURCE="${BASH_SOURCE[0]}"
while [ -h "$SOURCE" ]; do 
  SCRIPT_DIR="$( cd -P "$( dirname "$SOURCE" )" && pwd )"
  SOURCE="$(readlink "$SOURCE")"
  [[ $SOURCE != /* ]] && SOURCE="$SCRIPT_DIR/$SOURCE"
done
SCRIPT_DIR="$( cd -P "$( dirname "$SOURCE" )" && pwd )"
echo "当前脚本路径: $SCRIPT_DIR"

# === 2. Runtime config loader (Flat config, zero dependency) ===
RUNTIME_CONF="${SCRIPT_DIR}/etc/runtime.conf"
declare -A RUNTIME
if [ -f "$RUNTIME_CONF" ]; then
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

# === 4. 添加 TensorRT 路径到 shell 配置 ===
add_tensorrt_path() {
  local TENSORRT_DIR="/usr/src/tensorrt"
  local CURRENT_SHELL
  CURRENT_SHELL=$(basename "$SHELL")

  # 根据当前 shell 选择 RC 文件
  local SHELL_RC
  case "$CURRENT_SHELL" in
    zsh)
      SHELL_RC="$HOME/.zshrc"
      ;;
    bash)
      SHELL_RC="$HOME/.bashrc"
      ;;
    *)
      # 其他 shell 默认写入 bashrc
      SHELL_RC="$HOME/.bashrc"
      ;;
  esac
  echo "[INFO] 当前 shell: $CURRENT_SHELL → 使用配置文件: $SHELL_RC"
  
  # ① 检查当前环境是否已有 TENSORRT_DIR
  if printenv | grep -q "^TENSORRT_DIR="; then
    echo "[SKIP] 环境变量中已存在 TENSORRT_DIR"
    return
  fi
  
  # ② 检查配置文件中是否已有未被注释的 TENSORRT_DIR
  if grep -Eq "^[^#]*TENSORRT_DIR=" "$SHELL_RC"; then
    echo "[SKIP] $SHELL_RC 中已存在有效的 TENSORRT_DIR 设置"
    return
  fi
  
  # ③ 若不存在，则追加写入
  {
    echo ""
    echo "# Added by westlake policy deploy init_setup.sh"
    echo "export TENSORRT_DIR=$TENSORRT_DIR"
  } >> "$SHELL_RC"
  echo "[OK] 已将 TensorRT 路径添加到 $SHELL_RC"
}

# === 5. 安装 HASP udev 规则 ===
install_hasp_rule() {
  local RULE_FILE="${SCRIPT_DIR}/etc/80-hasp.rules"
  if [ ! -f "$RULE_FILE" ]; then
    echo "[ERROR] $RULE_FILE not found in current directory!"
    exit 1
  fi
  echo "[INFO] Installing HASP rule..."
  sudo cp "$RULE_FILE" /etc/udev/rules.d/
  sudo udevadm control --reload-rules && sudo udevadm trigger
  echo "[OK] HASP udev rule installed."
}

# === 6. 注册系统可执行文件 ===
install_exec_links() {
  local BIN_DIR="/usr/local/bin"
  local SRC_DIR="$(pwd)"

  for exe in test_connection* run_westlake*; do
    if [ -f "$exe" ]; then
      sudo chmod +x "$exe"
      local link_name="${exe%.*}"
      local target_path="$BIN_DIR/$link_name"

      # 检查目标文件是否存在
      if [ -e "$target_path" ]; then
        read -p "[WARN] $target_path 已存在，是否覆盖？[y/N]: " confirm
        confirm=${confirm,,}  # 转为小写
        if [[ "$confirm" != "y" && "$confirm" != "yes" ]]; then
          echo "[SKIP] 跳过 $exe"
          continue
        fi
      fi

      # 创建/覆盖符号链接
      sudo ln -sf "$SRC_DIR/$exe" "$target_path"
      echo "[OK] Linked $exe -> $target_path"
    fi
  done
}

# === 7. 安装tmux ===
install_tmux() {
  # 检查 tmux 是否已安装
  if command -v tmux >/dev/null 2>&1; then
      echo "tmux is already installed."
      return
  fi
  echo "tmux not found, preparing to install..."
  # 获取 Ubuntu 版本号（如 20.04 或 22.04）
  UBUNTU_VERSION=$(lsb_release -rs)
  echo "Detected Ubuntu version: $UBUNTU_VERSION"
  # 提取主版本号（去掉小数点后面的部分）
  UBUNTU_MAJOR_VERSION=${UBUNTU_VERSION%%.*}
  echo "Ubuntu major version: $UBUNTU_MAJOR_VERSION"
  DEB_FILE=""
  # 根据系统主版本号选择对应包
  if [[ "$UBUNTU_MAJOR_VERSION" == "20" ]]; then
      local DEB_FILE="${SCRIPT_DIR}/etc/tmux/tmux_3.0a-2ubuntu0.4_arm64.deb"
  elif [[ "$UBUNTU_MAJOR_VERSION" == "22" ]]; then
      local DEB_FILE="${SCRIPT_DIR}/etc/tmux/tmux_3.2a-4ubuntu0.2_arm64.deb"
  elif [[ "$UBUNTU_MAJOR_VERSION" == "24" ]]; then
      local DEB_FILE="${SCRIPT_DIR}/etc/tmux/tmux_3.4-1ubuntu0.1_arm64.deb"
  else
      echo "Unsupported Ubuntu version: $UBUNTU_VERSION"
      return
  fi
  # 检查文件是否存在
  if [[ ! -f "$DEB_FILE" ]]; then
      echo "Error: $DEB_FILE not found in current directory."
      return
  fi
  echo "Installing $DEB_FILE ..."
  sudo dpkg -i "$DEB_FILE"
  # # 自动修复依赖
  # echo "Fixing dependencies..."
  # sudo apt -f install -y
  echo "tmux installation finished."
}

# === 8. 创建 switch_model systemd 服务 ===
install_switch_model_service() {
  local SERVICE_NAME="switch_model"
  local SERVICE_FILE="/etc/systemd/system/$SERVICE_NAME.service"
  local RUN_MODEL_PATH="${SCRIPT_DIR}/bin/switch_model"
  local DDS_CFG_PATH="$SCRIPT_DIR/etc/cyclonedds.xml"

  # === 若可执行文件不存在，则跳过安装 ===
  if [ ! -f "$RUN_MODEL_PATH" ]; then
    # echo "[INFO] 未发现 $RUN_MODEL_PATH，跳过 $SERVICE_NAME systemd 服务安装"
    return 0
  fi
  # ======================================

  # 检查 cyclonedds.xml
  if [ ! -f "$DDS_CFG_PATH" ]; then
    echo "[ERROR] 找不到 DDS 配置文件: $DDS_CFG_PATH"
    echo "[ERROR] 请确保 cyclonedds.xml 放在 $SCRIPT_DIR/etc/ 下"
    return 1
  fi

  echo "[INFO] 创建 systemd 服务文件..."
  sudo tee "$SERVICE_FILE" > /dev/null <<EOF
[Unit]
Description=WestLake $SERVICE_NAME Service
After=network-online.target
Wants=network-online.target

[Service]
Type=simple
ExecStart=/bin/bash -lc 'export LD_LIBRARY_PATH=$LD_LIBRARY_PATH && exec $RUN_MODEL_PATH -c ${TASK_NAME} --mode sim2real --net eth0 -d cuda --engine tensorrt --hands_type box --topic_name ${TOPIC_TYPE} --lang en --webctrl'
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

  echo "[INFO] 重新加载 systemd 配置..."
  sudo systemctl daemon-reload

  echo "[INFO] 启用并启动 $SERVICE_NAME 服务..."
  sudo systemctl enable "$SERVICE_NAME"
  sudo systemctl restart "$SERVICE_NAME"

  echo "[OK] $SERVICE_NAME systemd 服务已创建并启动"
  echo "[INFO] 查看日志: journalctl -u $SERVICE_NAME -f"
}

# === 9. Set robot id ===
set_robot_id() {
  local YAML_FILE="${SCRIPT_DIR}/share/policy_deploy/config/base.yaml"

  if [ -z "$CLI_ROBOT_ID" ]; then
    return 0
  fi

  if [ ! -f "$YAML_FILE" ]; then
    echo "[ERROR] base.yaml not found: $YAML_FILE"
    return 1
  fi

  echo "[INFO] Updating robot_id = $CLI_ROBOT_ID in $YAML_FILE"
  sed -i "s/^robot_id:[[:space:]]*.*/robot_id: ${CLI_ROBOT_ID}/" "$YAML_FILE"
  echo "[OK] robot_id updated to $CLI_ROBOT_ID"
}

# === 主执行逻辑 ===
echo "==================== 初始化开始 ===================="
add_tensorrt_path
install_hasp_rule
install_exec_links
install_tmux
install_switch_model_service
set_robot_id
echo "==================== 初始化完成 ===================="
echo "请重新打开终端以使环境变量生效。"

