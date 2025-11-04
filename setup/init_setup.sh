#!/bin/bash
# ===============================================================
#  初始化部署脚本 (for Jetson / policy_deploy)
#  功能：
#    1. 添加 TensorRT 环境变量
#    2. 安装 HASP 规则文件
#    3. 注册 test_connection 和 run_g1 为系统可执行命令
# ===============================================================

set -e  # 出错即退出

# === 1. 添加 TensorRT 路径到 shell 配置 ===
add_tensorrt_path() {
  local TENSORRT_DIR="/usr/src/tensorrt"
  local SHELL_RC="$HOME/.bashrc"

  # if use zsh
  if [ -n "$ZSH_VERSION" ] || [ -f "$HOME/.zshrc" ]; then
    SHELL_RC="$HOME/.zshrc"
  fi

  if ! grep -q "TENSORRT_DIR=" "$SHELL_RC"; then
    echo "# Added by policy deploy init_setup.sh" >> "$SHELL_RC"
    echo "export TENSORRT_DIR=$TENSORRT_DIR" >> "$SHELL_RC"
    echo "[OK] TensorRT path added to $SHELL_RC"
  else
    echo "[SKIP] TensorRT path already exists in $SHELL_RC"
  fi
}

# === 2. 安装 HASP udev 规则 ===
install_hasp_rule() {
  local RULE_FILE="80-hasp.rules"
  if [ ! -f "$RULE_FILE" ]; then
    echo "[ERROR] $RULE_FILE not found in current directory!"
    exit 1
  fi
  echo "[INFO] Installing HASP rule..."
  sudo cp "$RULE_FILE" /etc/udev/rules.d/
  sudo udevadm control --reload-rules && sudo udevadm trigger
  echo "[OK] HASP udev rule installed."
}

# === 3. 注册系统可执行文件 ===
install_exec_links() {
  local BIN_DIR="/usr/local/bin"
  local SRC_DIR="$(pwd)"  # 假设当前目录中包含脚本
  local EXEC_FILES=("test_connection" "run_westlake")

  for exe in "${EXEC_FILES[@]}"; do
    if [ -f "$SRC_DIR/$exe" ]; then
      sudo ln -s"$SRC_DIR/$exe" "$BIN_DIR/$exe"
      sudo chmod +x "$SRC_DIR/$exe"
      echo "[OK] Linked $exe to $BIN_DIR/$exe"
    else
      echo "[WARN] $exe not found in current directory, skip."
    fi
  done
}

# === 主执行逻辑 ===
echo "==================== 初始化开始 ===================="
add_tensorrt_path
install_hasp_rule
install_exec_links
echo "==================== 初始化完成 ===================="
echo "👉 请重新打开终端以使环境变量生效。"

