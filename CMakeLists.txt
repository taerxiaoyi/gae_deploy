cmake_minimum_required(VERSION 3.5)
project(policy_deploy VERSION 1.0.0)

##################### Define logger standard #####################
add_compile_definitions(LOG_USE_COLOR=1)
add_compile_definitions(LOG_USE_PREFIX=1)
add_compile_definitions(LOG_ENABLE_DEBUG=1)

##################### Install standard #####################
include(GNUInstallDirs)

##################### RPATH Settings #####################
set(CMAKE_SKIP_BUILD_RPATH FALSE)
set(CMAKE_BUILD_WITH_INSTALL_RPATH FALSE)
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)
set(CMAKE_INSTALL_RPATH "$ORIGIN/../lib")

##################### 编译器设置 #####################
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wno-deprecated-declarations)
add_compile_definitions(PROJECT_SOURCE_DIR="${PROJECT_SOURCE_DIR}")

##################### Load CMake modules #####################
list(APPEND CMAKE_MODULE_PATH ${CMAKE_SOURCE_DIR}/library/robot_shared/cmake)
list(APPEND CMAKE_MODULE_PATH ${CMAKE_SOURCE_DIR}/cmake)
include(ColorMessage)
include(AddressSanitizer)
include(DetectPlatform)
include(BuildOptions)

##################### Enable Unitree SDK support #####################
option(USE_UNITREE_SDK "Enable Unitree SDK support" ${IS_LINUX})
if(USE_UNITREE_SDK)
    add_compile_definitions(USE_UNITREE_SDK)
endif()
color_message(STATUS cyan "[INFO] USE_UNITREE_SDK: ${USE_UNITREE_SDK}")

##################### Libtorch #####################
if (NOT DEFINED USE_TORCH)
    set(USE_TORCH ON)
endif()

# find libtorch
if (USE_TORCH)
    if (DEFINED ENV{LIBTORCH_DIR} AND EXISTS "$ENV{LIBTORCH_DIR}")
        set(CMAKE_PREFIX_PATH $ENV{LIBTORCH_DIR} ${CMAKE_PREFIX_PATH})
        find_package(Torch QUIET)
        if (Torch_FOUND)
            add_compile_definitions(USE_TORCH)
            color_message(STATUS cyan "[INFO] LibTorch found at $ENV{LIBTORCH_DIR}")
        else()
            color_message(STATUS cyan "[INFO] LibTorch not found in $ENV{LIBTORCH_DIR}, fallback to CUDA-only mode.")
            set(USE_TORCH OFF)
        endif()
    else()
        color_message(STATUS cyan "[INFO] LIBTORCH_DIR not set, skipping Torch integration.")
        set(USE_TORCH OFF)
    endif()
else()
    color_message(STATUS cyan "[INFO] Torch manually disabled by user.")
endif()

##################### GLFW + MuJoCo #####################
if (NOT DEFINED USE_GLFW)
    set(USE_GLFW ON)
endif()
if (NOT DEFINED USE_MUJOCO)
    set(USE_MUJOCO ON)
endif()
if (NOT USE_GLFW)
    set(USE_MUJOCO OFF)
endif()

# find glfw3
if (USE_GLFW)
    find_package(glfw3 QUIET)
    if (glfw3_FOUND OR GLFW_FOUND)
        set(USE_GLFW ON)
        color_message(STATUS cyan "[INFO] GLFW found")
        # === 只有当 USE_MUJOCO=ON 时才启用 MuJoCo ===
        if (USE_MUJOCO)
            add_compile_definitions(USE_GLFW)
            add_compile_definitions(USE_MUJOCO)
            color_message(STATUS cyan "[INFO] MuJoCo enabled - GLFW integration ON")
        else()
            add_compile_definitions(USE_GLFW)
            color_message(STATUS cyan "[INFO] MuJoCo manually disabled, only GLFW active")
        endif()
    else()
        set(USE_GLFW OFF)
        set(USE_MUJOCO OFF)
        color_message(STATUS yellow "[WARN] GLFW not found - disable both GLFW and MuJoCo")
    endif()
else()
    set(USE_GLFW OFF)
    set(USE_MUJOCO OFF)
    color_message(STATUS cyan "[INFO] GLFW manually disabled - MuJoCo also disabled")
endif()

##################### Path print #####################
set(ROBOT_SHARED_DIR    ${CMAKE_SOURCE_DIR}/library/robot_shared)                        # Set robot_shared path
set(UNITREE_SDK2_DIR    ${ROBOT_SHARED_DIR}/library/unitree_sdk2)                        # Set Unitree SDK path
set(YAML_DIR            ${ROBOT_SHARED_DIR}/library/yaml)                                # Set yaml path
set(WESTLAKE_SDK_DIR    ${ROBOT_SHARED_DIR}/library/wlrobot_cyclone_sdk)                 # Set Westlake Cyclone DDS SDK path             
set(TENSORRT_DIR        $ENV{TENSORRT_DIR})                                              # Set TensorRT path

color_message(STATUS cyan "[INFO] UNITREE_SDK2_DIR: ${UNITREE_SDK2_DIR}")
color_message(STATUS cyan "[INFO] YAML_DIR: ${YAML_DIR}")
color_message(STATUS cyan "[INFO] WESTLAKE_SDK_DIR: ${WESTLAKE_SDK_DIR}")

##################### detect tensorrt #####################
include(DetectTensorRT)

##################### Collect all cxx files Recursively #####################
file(GLOB_RECURSE ALL_SRC_FILES ${CMAKE_SOURCE_DIR}/src/*.cpp ${CMAKE_SOURCE_DIR}/src/*.c) 

##################### Exclude files according to rules #####################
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

if (NOT USE_GLFW)
    list(FILTER ALL_SRC_FILES EXCLUDE REGEX ".*/simulator/.*")
endif()

if (NOT USE_TORCH)
    list(FILTER ALL_SRC_FILES EXCLUDE REGEX ".*/libtorch/.*")
endif()

##################### Set final SRC_FILES #####################
set(SRC_FILES ${ALL_SRC_FILES})

##################### Add robot shared modules #####################
add_subdirectory(library/robot_shared)

##################### include dir #####################
include_directories(
    ${CMAKE_SOURCE_DIR}/include
)

##################### common libs list #####################
set(COMMON_LIBS
    ${TORCH_LIBRARIES}
    pthread

    # robot_shared
    robot_shared_utility
    robot_shared_eigen
    robot_shared_cyclonedds
    robot_shared_unitree_sdk2
    robot_shared_westlake_cyclonedds_sdk
    robot_shared_yaml
)

##################### Add additional libs according to rules #####################
if (NOT USE_TORCH)
    # --- Detect CUDA root path ---
    set(CUDA_ROOT_CANDIDATES
        /usr/local/cuda
        /usr/lib/cuda
    )

    foreach(ROOT ${CUDA_ROOT_CANDIDATES})
        if (EXISTS "${ROOT}/targets/aarch64-linux/include")
            set(CUDA_INCLUDE_DIRS "${ROOT}/targets/aarch64-linux/include")
            set(CUDA_LIB_DIR "${ROOT}/targets/aarch64-linux/lib")
            break()
        elseif (EXISTS "${ROOT}/include")
            set(CUDA_INCLUDE_DIRS "${ROOT}/include")
            if (EXISTS "${ROOT}/lib64")
                set(CUDA_LIB_DIR "${ROOT}/lib64")
            else()
                set(CUDA_LIB_DIR "${ROOT}/lib")
            endif()
            break()
        endif()
    endforeach()

    # --- Validate & link ---
    if (EXISTS "${CUDA_INCLUDE_DIRS}" AND EXISTS "${CUDA_LIB_DIR}/libcudart.so")
        include_directories(${CUDA_INCLUDE_DIRS})
        list(APPEND COMMON_LIBS "${CUDA_LIB_DIR}/libcudart.so")
        color_message(STATUS cyan "[INFO] CUDA detected: ${CUDA_LIB_DIR}")
    else()
        color_message(STATUS red "[ERROR] CUDA not found! Please check your installation.")
    endif()
endif()

if (USE_TENSORRT)
    include_directories(
        ${TENSORRT_DIR}/include
        ${CUDA_INCLUDE_DIRS}
    )
    link_directories(
        ${TENSORRT_DIR}/lib
        ${CUDA_LIB_DIR}
    )
    list(APPEND COMMON_LIBS
        nvinfer
    )
    color_message(STATUS cyan "[INFO] TensorRT enabled with CUDA from: ${CUDA_LIB_DIR}")
endif()

if (USE_ENCRYPTION)
    add_compile_definitions(USE_ENCRYPTION) 
    list(APPEND COMMON_LIBS robot_shared_encryption)
endif()

if (USE_GLFW)
    list(APPEND COMMON_LIBS glfw)
endif()

if (USE_MUJOCO)
    list(APPEND COMMON_LIBS robot_shared_mujoco)
endif()

##################### Add executable files #####################
function(add_policy_exec name)
    add_executable(${name} exec/${name}.cpp ${SRC_FILES})
    target_link_libraries(${name} PRIVATE ${COMMON_LIBS})
endfunction()

add_policy_exec(g1)
add_policy_exec(subscriber_class)
add_policy_exec(publisher_dds)
# add_policy_exec(robot_info_publisher)
# add_policy_exec(controller_listenser)

# if (USE_UNITREE_SDK AND USE_GLEW AND USE_MUJOCO)
#     add_policy_exec(simulate_robot)
#     add_policy_exec(check_G1Robot_input)
# endif()

##################### Install and CPack rules #####################
include(InstallRules)
# include(CPackConfig)
