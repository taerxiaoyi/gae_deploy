#!/usr/bin/env bash
set -e

BUILD_DIR="build"
INSTALL_DIR="install"

function info() { echo -e "\033[1;36m[INFO]\033[0m $1"; }
function ok()   { echo -e "\033[1;32m[OK]\033[0m $1"; }
function err()  { echo -e "\033[1;31m[ERROR]\033[0m $1"; }

# === Step 1: remove old dir ===
if [ -d "$BUILD_DIR" ]; then
    info "检测到旧的 build 目录，是否删除？(y/n)"
    read -r answer
    if [[ "$answer" =~ ^[Yy]$ ]]; then
        rm -rf "$BUILD_DIR"
        info "已删除旧的 build 目录。"
    fi
fi

if [ -d "$INSTALL_DIR" ]; then
    info "检测到旧的 install 目录，是否删除？(y/n)"
    read -r answer
    if [[ "$answer" =~ ^[Yy]$ ]]; then
        rm -rf "$INSTALL_DIR"
        info "已删除旧的 install 目录。"
    fi
fi

# === Step 1.5: 询问是否启用加密编译 ===
info "是否启用加密编译模式？(y/n)"
read -r encrypt_answer
if [[ "$encrypt_answer" =~ ^[Yy]$ ]]; then
    ENCRYPTION_MODE=ON
    RELEASE_MODE=ON
    info "🚀 自动进入对外发版模式 (RELEASE=ON)"
else
    ENCRYPTION_MODE=OFF
    # === Step 1.6: 非加密模式时询问是否发版 ===
    info "是否对外发版？(y/n)"
    read -r release_answer
    if [[ "$release_answer" =~ ^[Yy]$ ]]; then
        RELEASE_MODE=ON
    else
        RELEASE_MODE=OFF
    fi
fi

# === Step 1.7: if use web ctrl ===
info "是否启用 WebCtrl ?(y/n)"
read -r webctrl_answer
if [[ "$webctrl_answer" =~ ^[Yy]$ ]]; then
    WEBCTRL_MODE=ON
    info "🔒 enable web ctrl mode (WEBCTRL=ON)"
else
    WEBCTRL_MODE=OFF
    info "🔒 disable web ctrl mode (WEBCTRL=OFF)"
fi

# === Step 1.8: if use orin dec ===
info "是否启用 OrinDec ?(y/n)"
read -r orin_dec_answer
if [[ "$orin_dec_answer" =~ ^[Yy]$ ]]; then
    ORINDEC_MODE=ON
    info "🔒 enable orin dec mode (ORINDEC=ON)"
else
    WEBCTRL_MODE=OFF
    info "🔒 disable orin dec mode (ORINDEC=OFF)"
fi

# === Step 1.9: if install local mocap ===
info "是否 Install Local Mocap ?(y/n)"
read -r local_mocap_answer
if [[ "$local_mocap_answer" =~ ^[Yy]$ ]]; then
    LOCALMOCAP_MODE=ON
    info "🔒 enable local mocap mode (LOCALMOCAP=ON)"
else
    LOCALMOCAP_MODE=OFF
    info "🔒 disable local mocap mode (LOCALMOCAP=OFF)"
fi

# === Step 2: 生成构建系统 ===
info "正在生成 CMake 构建系统..."
cmake -B "$BUILD_DIR" -S . -DENCRYPTION="${ENCRYPTION_MODE}" -DRELEASE="${RELEASE_MODE}" -DWEBCTRL="${WEBCTRL_MODE}" -DORINDEC="${ORINDEC_MODE}" -DLOCALMOCAP="${LOCALMOCAP_MODE}"
ok "CMake 配置完成。"

# === Step 3: 编译项目 ===
info "正在编译项目..."
cmake --build "$BUILD_DIR" -j"$(nproc)"
ok "编译完成。"

# === Step 4: 安装到 install/ 目录 ===
info "正在安装到 ${INSTALL_DIR}/ ..."
cmake --install "$BUILD_DIR" --prefix "$INSTALL_DIR"
ok "安装完成。"

# ============================================================
# === Step 5: 打包 install 内容 ===
# ============================================================
# info "开始执行 CPack 打包..."

# # 确保 build 下存在打包配置
# if [ ! -f "${BUILD_DIR}/CPackConfig.cmake" ]; then
#     err "未找到 CPack 配置文件，请确认在 CMakeLists.txt 末尾包含 include(cmake/CPackConfig.cmake)"
#     exit 1
# fi

# (
#     cd "$BUILD_DIR"
#     cpack
# )

# # ============================================================
# # === Step 6: 显示打包结果 ===
# # ============================================================
# info "打包完成，生成的包："
# find "$BUILD_DIR" -maxdepth 2 -type f \( -name "*.tar.gz" -o -name "*.deb" \) -print

# ok "✅ 全流程完成：构建 → 安装 → 打包"
