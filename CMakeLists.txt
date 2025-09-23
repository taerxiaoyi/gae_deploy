cmake_minimum_required(VERSION 3.5)
project(policy_deploy)

# === 加载 robot_shared 的 CMake 模块 ===
list(APPEND CMAKE_MODULE_PATH ${CMAKE_SOURCE_DIR}/library/robot_shared/cmake)
include(ColorMessage)
include(AddressSanitizer)

# === 编译器设置 ===
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wno-deprecated-declarations)

add_definitions(-DPROJECT_SOURCE_DIR="${PROJECT_SOURCE_DIR}")

# ========== 平台识别与 Unitree SDK 设置（仅限 macOS / Linux） ==========
if(CMAKE_SYSTEM_NAME MATCHES "Darwin")
    set(CURRENT_PLATFORM "macos")
    set(USE_UNITREE_SDK_DEFAULT OFF)
elseif(CMAKE_SYSTEM_NAME MATCHES "Linux")
    set(USE_UNITREE_SDK_DEFAULT ON)
    if(CMAKE_SYSTEM_PROCESSOR STREQUAL "x86_64")
        set(CURRENT_PLATFORM "linux-x86_64")
    elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64|ARM64")
        set(CURRENT_PLATFORM "linux-aarch64")
    else()
        color_message(FATAL_ERROR red "[ERROR] Unsupported Linux architecture: ${CMAKE_SYSTEM_PROCESSOR}")
    endif()
else()
    color_message(FATAL_ERROR red "[ERROR] Unsupported platform: ${CMAKE_SYSTEM_NAME}")
endif()

option(USE_UNITREE_SDK "Enable Unitree SDK support (only for Linux)" ${USE_UNITREE_SDK_DEFAULT})
if(USE_UNITREE_SDK)
    add_definitions(-DUSE_UNITREE_SDK)
endif()
color_message(STATUS cyan "[INFO] System: ${CMAKE_SYSTEM_NAME}")
color_message(STATUS cyan "[INFO] Detected platform: ${CURRENT_PLATFORM}")
color_message(STATUS cyan "[INFO] USE_UNITREE_SDK: ${USE_UNITREE_SDK}")

set(CMAKE_PREFIX_PATH   $ENV{LIBTORCH_DIR} ${CMAKE_PREFIX_PATH})                         # Add libtorch path
set(ROBOT_SHARED_DIR    ${CMAKE_SOURCE_DIR}/library/robot_shared)                        # Set robot_shared path
set(MUJOCO_DIR          ${ROBOT_SHARED_DIR}/library/mujoco)                              # Set Mujoco path
set(UNITREE_SDK2_DIR    ${ROBOT_SHARED_DIR}/library/unitree_sdk2)                        # Set Unitree SDK path
set(WESTLAKE_SDK        ${ROBOT_SHARED_DIR}/library/wlrobot_cyclone_sdk)                 # Set Westlake Cyclone DDS SDK path             
set(TENSORRT_DIR        $ENV{TENSORRT_DIR})                                              # Set TensorRT path
set(CUDA_DIR            $ENV{CUDA_DIR})                                                  # Set CUDA path

color_message(STATUS cyan "[INFO] LIBTORCH_DIR: $ENV{LIBTORCH_DIR}")
color_message(STATUS cyan "[INFO] MUJOCO_DIR: ${MUJOCO_DIR}")
color_message(STATUS cyan "[INFO] UNITREE_SDK2_DIR: ${UNITREE_SDK2_DIR}")
color_message(STATUS cyan "[INFO] WESTLAKE_SDK: ${WESTLAKE_SDK}")

# 根据 TENSORRT_DIR 是否存在自动判断是否使用 TensorRT
if(DEFINED TENSORRT_DIR)
    set(USE_TENSORRT ON)
    add_definitions(-DUSE_TENSORRT)
    color_message(STATUS cyan "[INFO] USE_TENSORRT: ${USE_TENSORRT} (${TENSORRT_DIR})")
    
    # 平台区分
    if(CURRENT_PLATFORM STREQUAL "linux-x86_64")
        set(_TRT_HEADER "${TENSORRT_DIR}/include/NvInferVersion.h")
    elseif(CURRENT_PLATFORM STREQUAL "linux-aarch64")
        set(_TRT_HEADER "/usr/include/aarch64-linux-gnu/NvInferVersion.h")
    endif()

    if(NOT EXISTS "${_TRT_HEADER}")
        message(FATAL_ERROR "TensorRT header not found: ${_TRT_HEADER}")
    endif()

    # 提取版本号
    file(READ "${_TRT_HEADER}" NVCONTENT)
    string(REGEX MATCH "#define[ \t]+TRT_MAJOR_ENTERPRISE[ \t]+([0-9]+)" _m "${NVCONTENT}")
    if(CMAKE_MATCH_1)
        set(NVINFER_MAJOR "${CMAKE_MATCH_1}")
    else()
        string(REGEX MATCH "#define[ \t]+NV_TENSORRT_MAJOR[ \t]+([0-9]+)" _m2 "${NVCONTENT}")
        set(NVINFER_MAJOR "${CMAKE_MATCH_1}")
    endif()
    color_message(STATUS cyan "[INFO] Detected TensorRT major version: ${NVINFER_MAJOR}")
else()
    set(USE_TENSORRT OFF)
    color_message(STATUS cyan "[INFO] USE_TENSORRT: ${USE_TENSORRT} (TENSORRT_DIR not set or invalid ${TENSORRT_DIR})")
endif()

# 查找依赖库
find_package(Torch REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(YAMLCPP REQUIRED yaml-cpp)
pkg_check_modules(GLFW REQUIRED glfw3) 

# 递归收集所有 .cpp 文件
file(GLOB_RECURSE ALL_SRC_FILES ${CMAKE_SOURCE_DIR}/src/*.cpp ${CMAKE_SOURCE_DIR}/src/*.c) 

# 条件排除目录
if (NOT USE_UNITREE_SDK)
    list(FILTER ALL_SRC_FILES EXCLUDE REGEX ".*/real/.*")
endif()

if (NOT USE_TENSORRT)
    list(FILTER ALL_SRC_FILES EXCLUDE REGEX ".*/tensorrt/.*")
else()
    if(${NVINFER_MAJOR} LESS 10)
        add_definitions(-DUSE_TRT8)
        list(FILTER ALL_SRC_FILES EXCLUDE REGEX ".*/TensorRT10InferenceEngine.*")
    else()
        add_definitions(-DUSE_TRT10)
        list(FILTER ALL_SRC_FILES EXCLUDE REGEX ".*/TensorRT8InferenceEngine.*")
    endif()
endif()

set(SRC_FILES ${ALL_SRC_FILES})

add_subdirectory(library/robot_shared)

# 包含头文件
include_directories(
    ${YAMLCPP_INCLUDE_DIRS}
    ${GLFW_INCLUDE_DIRS}
    ${CMAKE_SOURCE_DIR}/include
)

# 链接库目录
link_directories(
    ${YAMLCPP_LIBRARY_DIRS}
    ${GLFW_LIBRARY_DIRS}
)

# 公共库列表
set(COMMON_LIBS
    ${TORCH_LIBRARIES}
    yaml-cpp
    ${GLFW_LIBRARIES}
    pthread

    # robot_shared
    robot_shared_utility
    robot_shared_eigen
    robot_shared_mujoco
    robot_shared_cyclonedds
    robot_shared_unitree_sdk2
    robot_shared_westlake_cyclonedds_sdk
)

# if use tensorrt, add tensorrt and cuda libraries
if (USE_TENSORRT)
    include_directories(
        ${TENSORRT_DIR}/include
        ${CUDA_DIR}/include
    )
    link_directories(
        ${TENSORRT_DIR}/lib
        ${CUDA_DIR}/lib64
    )
    list(APPEND COMMON_LIBS
        nvinfer  
    )
endif()

# ===== 添加可执行文件 =====
add_executable(g1 exec/g1.cpp ${SRC_FILES})
target_link_libraries(g1 ${COMMON_LIBS})

# # 真机部署（仅在启用Unitree SDK时编译）
# if (USE_UNITREE_SDK)
#     # add_executable(simulate_robot exec/simulate_robot.cpp ${SRC_FILES})
#     # target_link_libraries(simulate_robot ${COMMON_LIBS})

#     # add_executable(check_G1Robot_input exec/check_G1Robot_input.cpp ${SRC_FILES})
#     # target_link_libraries(check_G1Robot_input ${COMMON_LIBS})
# endif()

# add_executable(subscriber exec/subscriber_dds.cpp ${SRC_FILES})
# target_link_libraries(subscriber ${COMMON_LIBS})

add_executable(subscriber_class exec/subscriber_dds_class.cpp ${SRC_FILES})
target_link_libraries(subscriber_class ${COMMON_LIBS})

# add_executable(publisher exec/publisher_dds.cpp ${SRC_FILES})
# target_link_libraries(publisher ${COMMON_LIBS})
