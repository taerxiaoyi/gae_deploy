cmake_minimum_required(VERSION 3.10)
project(wlrobot2_sdk LANGUAGES CXX)

# ========================================================
# 1) CycloneDDS 路径（来自 robot_shared/unitree_sdk2）
# ========================================================
set(UNITREE_SDK2_DIR
    ${CMAKE_CURRENT_SOURCE_DIR}/../robot_shared/library/unitree_sdk2)

set(CYCLONEDDS_INCLUDE_DIR
    ${UNITREE_SDK2_DIR}/thirdparty/include)

set(CYCLONEDDS_LIBRARY_DIR
    ${UNITREE_SDK2_DIR}/thirdparty/lib/${CMAKE_SYSTEM_PROCESSOR})

# ========================================================
# 2) SDK include + src 源码
# ========================================================
file(GLOB WLROBOT2_HEADERS
    include/wlrobot2/robot/channel/*.hpp
    include/wlrobot2/idl/hg/*.hpp
)

file(GLOB WLROBOT2_SOURCES
    src/wlrobot2/idl/hg/*.cpp
)

# ========================================================
# 3) 构建静态库 wlrobot2_sdk
# ========================================================
add_library(wlrobot2_sdk STATIC
    ${WLROBOT2_HEADERS}
    ${WLROBOT2_SOURCES}
)

# ========================================================
# 4) include 目录导出
# ========================================================
target_include_directories(wlrobot2_sdk PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CYCLONEDDS_INCLUDE_DIR}
    ${CYCLONEDDS_INCLUDE_DIR}/ddscxx
)

# ========================================================
# 5) 链接 CycloneDDS 库
# ========================================================
target_link_directories(wlrobot2_sdk PUBLIC
    ${CYCLONEDDS_LIBRARY_DIR}
)

target_link_libraries(wlrobot2_sdk PUBLIC
    ddscxx
    ddsc
)

target_compile_features(wlrobot2_sdk PUBLIC cxx_std_17)

