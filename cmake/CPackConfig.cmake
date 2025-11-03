# ======================================================
# === CPack 配置文件：自动打包 install 目录 ===
# ======================================================

# 读取项目版本信息
set(CPACK_PACKAGE_NAME "${PROJECT_NAME}")
set(CPACK_PACKAGE_VERSION "${PROJECT_VERSION}")
set(CPACK_PACKAGE_CONTACT "zhijiehe97@gmail.com")
set(CPACK_PACKAGE_VENDOR "Westlake Robotics")

# 打包后的文件名格式
set(CPACK_PACKAGE_FILE_NAME
    "${CPACK_PACKAGE_NAME}-${CPACK_PACKAGE_VERSION}-${CMAKE_SYSTEM_NAME}-${CMAKE_SYSTEM_PROCESSOR}"
)

# 打包格式：可选 TGZ / ZIP / DEB / RPM
set(CPACK_GENERATOR "TGZ")   # 简单通用：tar.gz 格式
# set(CPACK_GENERATOR "DEB") # 如果需要 .deb 包可以启用

# ======================================================
# === 包含哪些内容
# ======================================================

set(CPACK_PACKAGING_INSTALL_PREFIX "/")

# 指明：打包时从哪里抓取安装的产物
set(CPACK_INSTALL_CMAKE_PROJECTS
    "${CMAKE_BINARY_DIR};${PROJECT_NAME};ALL;/"
)

# ======================================================
# === 系统信息 (可选)
# ======================================================
set(CPACK_PACKAGE_DESCRIPTION_SUMMARY "High-performance robot control deployment system.")
set(CPACK_PACKAGE_CONTACT "support@westlakerobot.com")
set(CPACK_PACKAGE_RELEASE 1)
set(CPACK_SYSTEM_NAME "${CMAKE_SYSTEM_NAME}-${CMAKE_SYSTEM_PROCESSOR}")

# ======================================================
# === 如果生成 .deb 包，可选依赖项
# ======================================================
set(CPACK_DEBIAN_PACKAGE_MAINTAINER "Westlake Robotics Team")
set(CPACK_DEBIAN_PACKAGE_SECTION "robotics")
set(CPACK_DEBIAN_PACKAGE_PRIORITY "optional")
set(CPACK_DEBIAN_PACKAGE_ARCHITECTURE "${CMAKE_SYSTEM_PROCESSOR}")
set(CPACK_DEBIAN_PACKAGE_DEPENDS "libc6, libstdc++6")

# ======================================================
# === 包含 CPack 模块 ===
# ======================================================
include(CPack)

