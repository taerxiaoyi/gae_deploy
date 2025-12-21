#!/bin/bash
# ===============================================================
#  卸载部署脚本 (for Jetson / policy_deploy)
#  功能：
#    1. 删除 TensorRT 环境变量配置
#    2. 移除 HASP 规则文件
#    3. 删除 test_connection 和 run_westlake 的系统链接
# ===============================================================

set -e

# === 1. 删除 TensorRT 环境变量 ===
remove_tensorrt_path() {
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

  echo "[INFO] 检查 $SHELL_RC 中的 TensorRT 设置..."
  if grep -q "# Added by westlake policy deploy init_setup.sh" "$SHELL_RC"; then
    echo "[INFO] 检测到自动添加的 TensorRT 配置，正在删除..."
    # 精确删除两行：注释行 和 export 行
    sed -i '/# Added by westlake policy deploy init_setup.sh/{N;/export TENSORRT_DIR=\/usr\/src\/tensorrt/d;}' "$SHELL_RC"
    echo "[OK] 已删除 TensorRT 路径配置"
  else
    echo "[SKIP] 未发现自动添加的 TensorRT 配置"
  fi
}

# === 2. 删除 HASP udev 规则 ===
remove_hasp_rule() {
  local RULE_PATH="/etc/udev/rules.d/80-hasp.rules"
  if [ -f "$RULE_PATH" ]; then
    echo "[INFO] Removing HASP rule..."
    sudo rm -f "$RULE_PATH"
    sudo udevadm control --reload-rules && sudo udevadm trigger
    echo "[OK] HASP rule 已删除"
  else
    echo "[SKIP] 未检测到 HASP 规则文件 ($RULE_PATH)"
  fi
}

# === 3. 删除系统可执行链接 ===
remove_exec_links() {
  local BIN_DIR="/usr/local/bin"
  for exe in test_connection* run_westlake*; do
    local link_name="${exe%.*}"
    local target="$BIN_DIR/$link_name"
    if [ -L "$target" ]; then
      echo "[INFO] Removing link $target ..."
      sudo rm -f "$target"
      echo "[OK] 已删除链接 $target"
    fi
  done
}

# === 4. 停止并删除 switch_model systemd 服务 ===
remove_switch_model_service() {
  local SERVICE_NAME="switch_model"
  local SERVICE_FILE="/etc/systemd/system/$SERVICE_NAME.service"

  if [ -f "$SERVICE_FILE" ]; then
    echo "[INFO] 停止 $SERVICE_NAME 服务..."
    sudo systemctl stop "$SERVICE_NAME" || true

    echo "[INFO] 禁用开机启动..."
    sudo systemctl disable "$SERVICE_NAME" || true

    echo "[INFO] 删除 systemd 服务文件..."
    sudo rm -f "$SERVICE_FILE"

    echo "[INFO] 重新加载 systemd 配置..."
    sudo systemctl daemon-reload

    echo "[OK] $SERVICE_NAME 服务已卸载"
  else
    echo "[SKIP] 未检测到 $SERVICE_NAME 服务文件 ($SERVICE_FILE)"
  fi
}

# === 主逻辑 ===
echo "==================== 卸载开始 ===================="
remove_tensorrt_path
remove_hasp_rule
remove_exec_links
remove_switch_model_service
echo "==================== 卸载完成 ===================="
echo "👉 建议重新打开终端以刷新环境变量。"
