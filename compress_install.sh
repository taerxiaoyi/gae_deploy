#!/usr/bin/env bash
set -e

INSTALL_DIR="install"
OUTPUT_DIR="packages"
COMPANY_NAME="WestLake Robotics"

# === 彩色输出 ===
function info() { echo -e "\033[1;36m[INFO]\033[0m $1"; }
function ok()   { echo -e "\033[1;32m[OK]\033[0m $1"; }
function err()  { echo -e "\033[1;31m[ERROR]\033[0m $1"; }

# ============================================================
# === Step 1: 检查 install 目录 ===
# ============================================================
if [ ! -d "$INSTALL_DIR" ]; then
    err "未找到 ${INSTALL_DIR}/ 目录，请先执行构建安装。"
    exit 1
fi
mkdir -p "$OUTPUT_DIR"

# ============================================================
# === Step 2: 检测系统平台与软件版本 ===
# ============================================================
info "检测系统环境..."

# 架构信息
ARCH_RAW=$(uname -m)
case "$ARCH_RAW" in
    x86_64) ARCH="x86_64" ;;
    amd64)  ARCH="x86_64" ;;
    aarch64) ARCH="aarch64" ;;
    arm64) ARCH="aarch64" ;;
    *) ARCH="$ARCH_RAW" ;;
esac

# Ubuntu 版本
UBUNTU_VER=$(lsb_release -rs 2>/dev/null)
[ -z "$UBUNTU_VER" ] && UBUNTU_VER="unknown"

# CUDA 版本
CUDA_VER=$(dpkg -l | grep "cuda-toolkit-" | awk '{print $2}' | sed 's/cuda-toolkit-//' | head -n1)
if [ -z "$CUDA_VER" ] && command -v nvcc >/dev/null 2>&1; then
    CUDA_VER=$(nvcc --version | grep "release" | awk '{print $6}' | cut -d',' -f1)
fi
[ -z "$CUDA_VER" ] && CUDA_VER="none"

# TensorRT 版本
TRT_VER=$(dpkg -l | grep "libnvinfer" | awk '{print $3}' | head -n1 | cut -d'-' -f1)
# 如果 dpkg 查不到，就尝试从 TENSORRT_DIR 环境变量中检测
if [ -z "$TRT_VER" ] || [ "$TRT_VER" = "none" ]; then
    if [ -n "$TENSORRT_DIR" ] && [ -f "${TENSORRT_DIR}/include/NvInferVersion.h" ]; then
        TRT_MAJOR=$(grep "#define NV_TENSORRT_MAJOR" ${TENSORRT_DIR}/include/NvInferVersion.h | awk '{print $3}')
        TRT_MINOR=$(grep "#define NV_TENSORRT_MINOR" ${TENSORRT_DIR}/include/NvInferVersion.h | awk '{print $3}')
        TRT_PATCH=$(grep "#define NV_TENSORRT_PATCH" ${TENSORRT_DIR}/include/NvInferVersion.h | awk '{print $3}')
        TRT_VER="${TRT_MAJOR}.${TRT_MINOR}.${TRT_PATCH}"
        info "TensorRT Version detected from TENSORRT_DIR (${TENSORRT_DIR}) → ${TRT_VER}"
    fi
fi
# 如果仍未检测到
[ -z "$TRT_VER" ] && TRT_VER="none"

# JetPack 版本 (仅 Jetson)
JP_VER="none"
if [ -f /etc/nv_tegra_release ]; then
    JP_VER=$(grep -oE 'R[0-9]+(\.[0-9]+){0,2}' /etc/nv_tegra_release | head -n1 | sed 's/^R//')
fi
if dpkg -l | grep -q nvidia-jetpack; then
    JP_VER=$(dpkg -l | grep nvidia-jetpack | awk '{print $3}' | head -n1)
fi

# 构建时间戳
DATE_TAG=$(date +"%Y-%m-%d")

# 汇总显示
info "系统信息："
echo "  ➤ Arch:        ${ARCH}"
echo "  ➤ Ubuntu:      ${UBUNTU_VER}"
echo "  ➤ CUDA:        ${CUDA_VER}"
echo "  ➤ TensorRT:    ${TRT_VER}"
echo "  ➤ JetPack:     ${JP_VER}"
echo "  ➤ Time:        ${DATE_TAG}"

# ============================================================
# === Step 3: 生成压缩包名称 ===
# ============================================================
PKG_NAME="WLRobot_install_${ARCH}_ubuntu${UBUNTU_VER}_cuda${CUDA_VER}_trt${TRT_VER}_jp${JP_VER}.tar.gz"
PKG_PATH="${OUTPUT_DIR}/${PKG_NAME}"

# ============================================================
# === Step 4: 压缩 ===
# ============================================================
info "正在压缩 ${INSTALL_DIR}/ → ${PKG_PATH} ..."
tar -czf "$PKG_PATH" -C "$(dirname ${INSTALL_DIR})" "$(basename ${INSTALL_DIR})"
ok "✅ 压缩完成：${PKG_PATH}"

# ============================================================
# === Step 5: 写入版本记录 ===
# ============================================================
cat > "${OUTPUT_DIR}/version_info.txt" <<EOF
Build Time:  ${DATE_TAG}
Architecture: ${ARCH}
Ubuntu:       ${UBUNTU_VER}
CUDA:         ${CUDA_VER}
TensorRT:     ${TRT_VER}
JetPack:      ${JP_VER}
Package:      ${PKG_NAME}
Company:      ${COMPANY_NAME}
EOF

ok "已生成版本信息文件: ${OUTPUT_DIR}/version_info.txt"

