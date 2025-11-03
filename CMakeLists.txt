cmake_minimum_required(VERSION 3.5)
project(policy_deploy VERSION 1.0.0)

# define logger standard
add_compile_definitions(LOG_USE_COLOR=1)
add_compile_definitions(LOG_USE_PREFIX=1)

# === 安装规则 (标准 GNUInstallDirs 版本)
include(GNUInstallDirs)

# === RPATH 设置 === find external lib
set(CMAKE_SKIP_BUILD_RPATH FALSE)
set(CMAKE_BUILD_WITH_INSTALL_RPATH FALSE)
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)
set(CMAKE_INSTALL_RPATH "$ORIGIN/../lib")

# === 加载 robot_shared 的 CMake 模块 ===
list(APPEND CMAKE_MODULE_PATH ${CMAKE_SOURCE_DIR}/library/robot_shared/cmake)
list(APPEND CMAKE_MODULE_PATH ${CMAKE_SOURCE_DIR}/cmake)
include(ColorMessage)
include(AddressSanitizer)
include(DetectPlatform)
include(BuildOptions)

# === 编译器设置 ===
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wno-deprecated-declarations)

add_compile_definitions(PROJECT_SOURCE_DIR="${PROJECT_SOURCE_DIR}")

option(USE_UNITREE_SDK "Enable Unitree SDK support" ${IS_LINUX})
if(USE_UNITREE_SDK)
    add_compile_definitions(USE_UNITREE_SDK)
endif()
color_message(STATUS cyan "[INFO] USE_UNITREE_SDK: ${USE_UNITREE_SDK}")

set(CMAKE_PREFIX_PATH   $ENV{LIBTORCH_DIR} ${CMAKE_PREFIX_PATH})                         # Add libtorch path
set(ROBOT_SHARED_DIR    ${CMAKE_SOURCE_DIR}/library/robot_shared)                        # Set robot_shared path
set(MUJOCO_DIR          ${ROBOT_SHARED_DIR}/library/mujoco)                              # Set Mujoco path
set(UNITREE_SDK2_DIR    ${ROBOT_SHARED_DIR}/library/unitree_sdk2)                        # Set Unitree SDK path
set(YAML_DIR            ${ROBOT_SHARED_DIR}/library/yaml)                                # Set yaml path
set(WESTLAKE_SDK_DIR    ${ROBOT_SHARED_DIR}/library/wlrobot_cyclone_sdk)                 # Set Westlake Cyclone DDS SDK path             
set(TENSORRT_DIR        $ENV{TENSORRT_DIR})                                              # Set TensorRT path

color_message(STATUS cyan "[INFO] LIBTORCH_DIR: $ENV{LIBTORCH_DIR}")
color_message(STATUS cyan "[INFO] MUJOCO_DIR: ${MUJOCO_DIR}")
color_message(STATUS cyan "[INFO] UNITREE_SDK2_DIR: ${UNITREE_SDK2_DIR}")
color_message(STATUS cyan "[INFO] UNITREE_SDK2_DIR: ${YAML_DIR}")
color_message(STATUS cyan "[INFO] WESTLAKE_SDK_DIR: ${WESTLAKE_SDK_DIR}")

# detect tensorrt
include(DetectTensorRT)

# 查找依赖库
find_package(Torch REQUIRED)

# 查找GLFW3，但不强制要求
find_package(glfw3 QUIET)
if(glfw3_FOUND OR GLFW_FOUND)
    set(USE_GLFW ON)
    add_compile_definitions(USE_GLFW) 
    color_message(STATUS cyan "[INFO] GLFW found - enabling GLFW support")
else()
    set(USE_GLFW OFF)
    color_message(STATUS cyan "[INFO] GLFW not found - disabling GLFW support")
endif()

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
        add_compile_definitions(USE_TRT8)
        list(FILTER ALL_SRC_FILES EXCLUDE REGEX ".*/TensorRT10InferenceEngine.*")
    else()
        add_compile_definitions(USE_TRT10)
        list(FILTER ALL_SRC_FILES EXCLUDE REGEX ".*/TensorRT8InferenceEngine.*")
    endif()
endif()

# 条件排除GLFW相关文件
if (NOT USE_GLFW)
    list(FILTER ALL_SRC_FILES EXCLUDE REGEX ".*/simulator/.*")
endif()

set(SRC_FILES ${ALL_SRC_FILES})

add_subdirectory(library/robot_shared)

# 包含头文件
include_directories(
    ${CMAKE_SOURCE_DIR}/include
)

# 公共库列表
set(COMMON_LIBS
    ${TORCH_LIBRARIES}
    pthread

    # robot_shared
    robot_shared_utility
    robot_shared_eigen
    robot_shared_mujoco
    robot_shared_cyclonedds
    robot_shared_unitree_sdk2
    robot_shared_westlake_cyclonedds_sdk
    robot_shared_yaml
)

# if use tensorrt, add tensorrt libraries
if (USE_TENSORRT)
    include_directories(
        ${TENSORRT_DIR}/include
    )
    link_directories(
        ${TENSORRT_DIR}/lib
    )
    list(APPEND COMMON_LIBS
        nvinfer  
    )
endif()

if (USE_ENCRYPTION)
    list(APPEND COMMON_LIBS robot_shared_encryption)
endif()

if (USE_GLFW)
    list(APPEND COMMON_LIBS glfw)
endif()

# ===== 添加可执行文件 =====
function(add_policy_exec name)
    add_executable(${name} exec/${name}.cpp ${SRC_FILES})
    target_link_libraries(${name} PRIVATE ${COMMON_LIBS})
endfunction()

add_policy_exec(g1)
# add_policy_exec(subscriber_dds_class)
# add_policy_exec(publisher_dds)

# if (USE_UNITREE_SDK)
#     add_policy_exec(simulate_robot)
#     add_policy_exec(check_G1Robot_input)
# endif()

if (USE_ENCRYPTION)
    add_executable(hasp_example exec/hasp_example.cpp)
    target_link_libraries(hasp_example PRIVATE robot_shared_encryption)
endif()

include(InstallRules)
# include(CPackConfig)
