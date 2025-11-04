#!/bin/bash
# ===== 一键启动 G1 (自动进入 tmux) =====

# === 0. 参数处理 ===
PROJECT_NAME=${1:-policy_deploy_guoqing_0929}
BUILD_PATH=~/code/${PROJECT_NAME}/build

SESSION_NAME="g1_session"

# 需要在 tmux 中执行的命令
CMD="export CYCLONEDDS_URI=~/code/cyclonedds.xml && \
cd ${BUILD_PATH} && \
./g1 -c g1_eman -m sim2real --net eth0 -d cuda --engine tensorrt"

# 打印当前路径
echo "📁 当前项目路径: ${BUILD_PATH}"

# === 1. 检查 tmux 是否安装 ===
if ! command -v tmux &> /dev/null; then
    echo "❌ tmux 未安装，请执行: sudo apt install tmux"
    exit 1
fi

# === 2. 启动 / 进入 tmux 会话 ===
if tmux has-session -t $SESSION_NAME 2>/dev/null; then
    echo "🔁 进入已有会话: $SESSION_NAME"
    tmux attach -t $SESSION_NAME
else
    echo "🚀 启动并进入新的 tmux 会话: $SESSION_NAME"
    tmux new-session -s $SESSION_NAME "bash -c '$CMD'"
fi
