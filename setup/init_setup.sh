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

# === 2. 安装 HASP udev 规则 ===
install_hasp_rule() {
  local RULE_FILE="./etc/80-hasp.rules"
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

# === 主执行逻辑 ===
echo "==================== 初始化开始 ===================="
add_tensorrt_path
install_hasp_rule
install_exec_links
echo "==================== 初始化完成 ===================="
echo "👉 请重新打开终端以使环境变量生效。"


