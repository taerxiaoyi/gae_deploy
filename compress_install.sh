#!/usr/bin/env bash
set -e

INSTALL_DIR="install"
OUTPUT_DIR="packages"
POLICY_DEPLOY_DIR="install/share/policy_deploy"

function info() { echo -e "\033[1;36m[INFO]\033[0m $1"; }
function ok()   { echo -e "\033[1;32m[OK]\033[0m $1"; }
function err()  { echo -e "\033[1;31m[ERROR]\033[0m $1"; }

# === Step 1: check install dir ===
if [ ! -d "$INSTALL_DIR" ]; then
    err "cannot find ${INSTALL_DIR}/ directory, please run build_and_install.sh script frist"
    exit 1
fi
mkdir -p "$OUTPUT_DIR"

# === Step 1.5: check resources dir by runtime task if use WebCtrl ===
info "是否检查web ctrl?(y/n)"
read -r webctrl_answer
if [[ "$webctrl_answer" =~ ^[Yy]$ ]]; then
    RUNTIME_CONF="install/etc/runtime.conf"
    TASK_NAME=$(grep '^TASK=' "$RUNTIME_CONF" | cut -d'=' -f2-)
    TASK_CONFIG="${POLICY_DEPLOY_DIR}/config/publish/${TASK_NAME}.yaml"

    if [ -z "$TASK_NAME" ] || [ ! -f "$TASK_CONFIG" ]; then
        err "cannot find task config from ${RUNTIME_CONF}: ${TASK_CONFIG}"
        exit 1
    fi

    ROBOT_NAME=$(grep -m1 '^robot_name:' "$TASK_CONFIG" | awk '{print $2}')
    IS_PUBLISHED=$(grep -m1 '^is_published:' "$TASK_CONFIG" | awk '{print $2}')

    if [ -z "$ROBOT_NAME" ]; then
        err "cannot detect robot_name from ${TASK_CONFIG}"
        exit 1
    fi
    if [ "$IS_PUBLISHED" != "true" ]; then
        err "${TASK_CONFIG} is not published: is_published=${IS_PUBLISHED:-missing}"
        exit 1
    fi

    case "$ROBOT_NAME" in
        unitree_g1)
            RESOURCE_DIR="${POLICY_DEPLOY_DIR}/resources/robots/g1"
            POLICY_DIR="${POLICY_DEPLOY_DIR}/resources/policies/g1"
            ;;
        wlrobot_o1)
            RESOURCE_DIR="${POLICY_DEPLOY_DIR}/resources/robots/o1"
            POLICY_DIR="${POLICY_DEPLOY_DIR}/resources/policies/o1"
            ;;
        engine_pm01)
            RESOURCE_DIR="${POLICY_DEPLOY_DIR}/resources/robots/pm01"
            POLICY_DIR="${POLICY_DEPLOY_DIR}/resources/policies/pm01"
            ;;
       sber_green)
            RESOURCE_DIR="${POLICY_DEPLOY_DIR}/resources/robots/green"
            POLICY_DIR="${POLICY_DEPLOY_DIR}/resources/policies/green"
            ;;
        *)
            err "unsupported robot_name=${ROBOT_NAME} in ${TASK_CONFIG}"
            exit 1
            ;;
    esac

    if [ ! -d "$RESOURCE_DIR" ]; then
        err "cannot find ${RESOURCE_DIR} for robot_name=${ROBOT_NAME}"
        exit 1
    fi
    if [ -n "$POLICY_DIR" ] && [ ! -d "$POLICY_DIR" ]; then
        err "cannot find ${POLICY_DIR} for robot_name=${ROBOT_NAME}"
        exit 1
    fi
    ok "Resources check passed for TASK=${TASK_NAME}, robot_name=${ROBOT_NAME}"
fi

# === Step 2: detect system version ===
info "Detecting System Version..."

# Arch Info
ARCH_RAW=$(uname -m)
case "$ARCH_RAW" in
    x86_64) ARCH="x86_64" ;;
    amd64)  ARCH="x86_64" ;;
    aarch64) ARCH="aarch64" ;;
    arm64) ARCH="aarch64" ;;
    *) ARCH="$ARCH_RAW" ;;
esac

# Ubuntu Version
UBUNTU_VER=$(lsb_release -rs 2>/dev/null)
[ -z "$UBUNTU_VER" ] && UBUNTU_VER="unknown"

# CUDA Version
CUDA_VER=$(dpkg -l | grep "cuda-toolkit-" | awk '{print $2}' | sed 's/cuda-toolkit-//' | head -n1)
if [ -z "$CUDA_VER" ] && command -v nvcc >/dev/null 2>&1; then
    CUDA_VER=$(nvcc --version | grep "release" | awk '{print $6}' | cut -d',' -f1)
fi
[ -z "$CUDA_VER" ] && CUDA_VER="none"

# TensorRT Version
TRT_VER=$(dpkg -l | grep "libnvinfer" | awk '{print $3}' | head -n1 | cut -d'-' -f1)
# if cannot dectect from dpkg, try to find from TENSORRT_DIR environment variable
if [ -z "$TRT_VER" ] || [ "$TRT_VER" = "none" ]; then
    if [ -n "$TENSORRT_DIR" ] && [ -f "${TENSORRT_DIR}/include/NvInferVersion.h" ]; then
        TRT_MAJOR=$(grep "#define NV_TENSORRT_MAJOR" ${TENSORRT_DIR}/include/NvInferVersion.h | awk '{print $3}')
        TRT_MINOR=$(grep "#define NV_TENSORRT_MINOR" ${TENSORRT_DIR}/include/NvInferVersion.h | awk '{print $3}')
        TRT_PATCH=$(grep "#define NV_TENSORRT_PATCH" ${TENSORRT_DIR}/include/NvInferVersion.h | awk '{print $3}')
        TRT_VER="${TRT_MAJOR}.${TRT_MINOR}.${TRT_PATCH}"
        info "TensorRT Version detected from TENSORRT_DIR (${TENSORRT_DIR}) → ${TRT_VER}"
    fi
fi
[ -z "$TRT_VER" ] && TRT_VER="none"

# JetPack Version
JP_VER="none"
if [ -f /etc/nv_tegra_release ]; then
    JP_VER=$(grep -oE 'R[0-9]+(\.[0-9]+){0,2}' /etc/nv_tegra_release | head -n1 | sed 's/^R//')
fi
if dpkg -l | grep -q nvidia-jetpack; then
    JP_VER=$(dpkg -l | grep nvidia-jetpack | awk '{print $3}' | head -n1)
fi

# TimeStamp
DATE_TAG=$(date +"%Y-%m-%d")

# print
info "System Info:"
echo "  ➤ Arch:        ${ARCH}"
echo "  ➤ Ubuntu:      ${UBUNTU_VER}"
echo "  ➤ CUDA:        ${CUDA_VER}"
echo "  ➤ TensorRT:    ${TRT_VER}"
echo "  ➤ JetPack:     ${JP_VER}"
echo "  ➤ Time:        ${DATE_TAG}"

# === Step 2.5: Only save major version ===
UBUNTU_MAJOR=$(echo "$UBUNTU_VER" | cut -d'.' -f1)
CUDA_MAJOR=$(echo "$CUDA_VER" | grep -oE '^[0-9]+')
TRT_MAJOR=$(echo "$TRT_VER" | cut -d'.' -f1)

# === Step 3: compress packages name ===
PKG_NAME="WLRobot_${ARCH}_ubuntu${UBUNTU_MAJOR}_cuda${CUDA_MAJOR}_trt${TRT_MAJOR}.tar.gz"
PKG_PATH="${OUTPUT_DIR}/${PKG_NAME}"

# === Step 4: compress ===
info "Compressing ${INSTALL_DIR}/ → ${PKG_PATH} ..."
tar -czf "$PKG_PATH" -C "$(dirname ${INSTALL_DIR})" "$(basename ${INSTALL_DIR})"
ok "Compress complete! ${PKG_PATH}"

# === Step 5: Version Record ===
cat > "${OUTPUT_DIR}/version_info.txt" <<EOF
Build Time:   ${DATE_TAG}
System Arch:  ${ARCH}
Ubuntu:       ${UBUNTU_VER}
CUDA:         ${CUDA_VER}
TensorRT:     ${TRT_VER}
JetPack:      ${JP_VER}
Package:      ${PKG_NAME}
Company:      $(grep "^Company:" install/version_info.txt | cut -d':' -f2 | xargs)
Version:      $(grep "^Version:" install/version_info.txt | cut -d':' -f2 | xargs)
EOF

cp ${OUTPUT_DIR}/version_info.txt install/version_info.txt
ok "Generate Version file: ${OUTPUT_DIR}/version_info.txt"
