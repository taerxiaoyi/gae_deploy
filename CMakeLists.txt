cmake_minimum_required(VERSION 3.5)
project(policy_deploy VERSION 1.2.0.9)

##################### Load CMake core modules #####################
list(APPEND CMAKE_MODULE_PATH ${CMAKE_SOURCE_DIR}/library/robot_shared/cmake/core)
include(ColorMessage)
include(CompilerSetup)
include(LoggerSetup)
include(AddressSanitizer)
include(InstallAndRPathSetup)
include(DetectPlatform)

##################### Load CMake local modules #####################
list(APPEND CMAKE_MODULE_PATH ${CMAKE_SOURCE_DIR}/cmake)
include(BuildOptions)

##################### Load CMake modules #####################
list(APPEND CMAKE_MODULE_PATH ${CMAKE_SOURCE_DIR}/library/robot_shared/cmake/modules)
include(DetectTorch)
include(DetectOpenVINO)
include(DetectGLFW)
include(DetectTensorRT)
include(DetectUnitreeSDK)

##################### Export version macros #####################
add_compile_definitions(
    POLICY_DEPLOY_VERSION_MAJOR=${policy_deploy_VERSION_MAJOR}
    POLICY_DEPLOY_VERSION_MINOR=${policy_deploy_VERSION_MINOR}
    POLICY_DEPLOY_VERSION_PATCH=${policy_deploy_VERSION_PATCH}
    POLICY_DEPLOY_VERSION_STR="${policy_deploy_VERSION}"
)
color_message(STATUS cyan "[INFO] Policy Deploy version: ${policy_deploy_VERSION}")

##################### Add PROJECT_SOURCE_DIR #####################
add_compile_definitions(PROJECT_SOURCE_DIR="${PROJECT_SOURCE_DIR}")

##################### Path print #####################
set(ROBOT_SHARED_DIR    ${CMAKE_SOURCE_DIR}/library/robot_shared)                        # Set robot_shared path
set(UNITREE_SDK2_DIR    ${ROBOT_SHARED_DIR}/library/unitree_sdk2)                        # Set Unitree SDK path
set(YAML_DIR            ${ROBOT_SHARED_DIR}/library/yaml)                                # Set yaml path
set(CUSTOM_SDK_DIR      ${ROBOT_SHARED_DIR}/library/custom_cyclone_sdk)                  # Set Custom Cyclone DDS SDK path             
set(WESTLAKE_SDK_DIR    ${ROBOT_SHARED_DIR}/library/wlrobot_cyclone_sdk)                 # Set Westlake Cyclone DDS SDK path             

color_message(STATUS cyan "[INFO] UNITREE_SDK2_DIR: ${UNITREE_SDK2_DIR}")
color_message(STATUS cyan "[INFO] YAML_DIR: ${YAML_DIR}")
color_message(STATUS cyan "[INFO] CUSTOM_SDK_DIR: ${CUSTOM_SDK_DIR}")
color_message(STATUS cyan "[INFO] WESTLAKE_SDK_DIR: ${WESTLAKE_SDK_DIR}")

##################### Collect all cxx files Recursively #####################
file(GLOB_RECURSE ALL_SRC_FILES ${CMAKE_SOURCE_DIR}/src/*.cpp ${CMAKE_SOURCE_DIR}/src/*.c) 

##################### Exclude files according to rules #####################
if (NOT USE_UNITREE_SDK)
    list(FILTER ALL_SRC_FILES EXCLUDE REGEX ".*/real/.*")
endif()

if (NOT USE_TORCH)
    list(FILTER ALL_SRC_FILES EXCLUDE REGEX ".*/libtorch/.*")
endif()

if (NOT USE_OPENVINO)
    list(FILTER ALL_SRC_FILES EXCLUDE REGEX ".*/openvino/.*")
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

if (NOT USE_MUJOCO OR NOT USE_BODYPOSE)
    list(FILTER ALL_SRC_FILES EXCLUDE REGEX ".*/body_pose.*")
    list(FILTER ALL_SRC_FILES EXCLUDE REGEX ".*/BodyPoseMsg.*")
endif()

if (NOT USE_WEBCTRL)
    list(FILTER ALL_SRC_FILES EXCLUDE REGEX ".*/client/.*")
endif()

if (USE_CLOSEDLOOP)
    list(FILTER ALL_SRC_FILES EXCLUDE REGEX ".*/ModelListMsg[.]c$")
else()
    list(FILTER ALL_SRC_FILES EXCLUDE REGEX ".*/ModelListMsgV2[.]c$")
endif()

##################### Set final SRC_FILES #####################
set(SRC_FILES ${ALL_SRC_FILES})

##################### Add robot shared modules #####################
add_subdirectory(library/robot_shared)

##################### include dir ###############################
include_directories(${CMAKE_SOURCE_DIR}/include)

##################### common libs list #####################
set(COMMON_LIBS
    util
    pthread
    robot_shared_eigen
    robot_shared_yaml
    robot_shared_http
    robot_shared_utility
    robot_shared_cyclonedds
    robot_shared_unitree_sdk2
    robot_shared_custom_cyclonedds_sdk
    robot_shared_westlake_cyclonedds_sdk
    robot_shared_sber_cyclonedds_sdk
)

##################### Add additional libs according to rules #####################
if (USE_TORCH)
    add_compile_definitions(USE_TORCH)
    list(APPEND COMMON_LIBS ${TORCH_LIBRARIES})
endif()

if (NOT USE_TORCH AND USE_TENSORRT)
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

    include_directories(${CUDA_INCLUDE_DIRS})
    link_directories(${CUDA_LIB_DIR})
    color_message(STATUS cyan "[INFO] Enabled with CUDA from: ${CUDA_LIB_DIR}")
endif()

if (USE_OPENVINO)
    add_compile_definitions(USE_OPENVINO)
    list(APPEND COMMON_LIBS openvino::runtime)
endif()

if (USE_TENSORRT)
    add_compile_definitions(USE_TENSORRT)
    include_directories(${TENSORRT_DIR}/include)
    link_directories(${TENSORRT_DIR}/lib)
    list(APPEND COMMON_LIBS nvinfer)
endif()

if (USE_ENCRYPTION)
    add_compile_definitions(USE_ENCRYPTION) 
    list(APPEND COMMON_LIBS robot_shared_encryption)
endif()

if (USE_GLFW)
    add_compile_definitions(USE_GLFW)
    list(APPEND COMMON_LIBS robot_shared_glfw)
endif()

if (USE_MUJOCO)
    add_compile_definitions(USE_MUJOCO)
    list(APPEND COMMON_LIBS robot_shared_mujoco)
endif()

if (USE_ORINDEC)
    add_compile_definitions(USE_ORINDEC)
    list(APPEND COMMON_LIBS robot_shared_orindec)
endif()

if(USE_WEBCTRL)
    add_compile_definitions(USE_WEBCTRL)
endif()

if(USE_BODYPOSE)
    add_compile_definitions(USE_BODYPOSE)
endif()

if (USE_CLOSEDLOOP)
    add_compile_definitions(USE_CLOSEDLOOP=1)
else()
    add_compile_definitions(USE_CLOSEDLOOP=0)
endif()

add_library(common_obj OBJECT ${SRC_FILES})
target_include_directories(common_obj PUBLIC ${CMAKE_SOURCE_DIR}/include)
target_link_libraries(common_obj PUBLIC ${COMMON_LIBS})

##################### Add executable files #####################
list(APPEND CMAKE_MODULE_PATH ${CMAKE_SOURCE_DIR}/library/robot_shared/cmake/policy)
include(ExecutableHelpers)

add_policy_exec(g1 exec/)
add_policy_exec(publisher_MocapUEMsg exec/test/)
add_policy_exec(subscriber_MocapUEMsg exec/test/)
add_policy_exec(publisher_MocapUEHandMsg exec/test/)
add_policy_exec(subscriber_MocapUEHandMsg exec/test/)
add_policy_exec(subscriber_RobotUEData exec/test/)

if (USE_HANDTEST)
    add_policy_exec(hands_manipulation exec/hand/)
    add_policy_exec(subscriber_HandStateData exec/test/hand/)
endif()

if (USE_LOWSTATETEST)
    add_policy_exec(lowstate_parser exec/robot/)
endif()

if (USE_JOINTTEST)
    add_policy_exec(joint_manipulation exec/robot/)
endif()

if (USE_GIMBALTEST)
    add_policy_exec(gimbal_manipulation exec/gimbal/)
    add_policy_exec(publisher_MocapUEHeadGimbalMsg exec/test/gimbal/)
    add_policy_exec(subscriber_MocapUEHeadGimbalMsg exec/test/gimbal/)
    add_policy_exec(publisher_GimbalControl exec/test/gimbal/)
    add_policy_exec(subscriber_GimbalControl exec/test/gimbal/)
endif()

if(USE_WEBCTRL)
    add_policy_exec(switch_model exec/)
    add_policy_exec(subscriber_client exec/test/)
    add_policy_exec(publisher_client exec/test/)
endif()

if (USE_GLFW AND USE_MUJOCO)
    find_package(SDL2 QUIET)
    add_policy_exec(simulate_robot_mujoco exec/robot/)
    add_policy_exec(check_robot_status_mujoco exec/robot/)
    if(SDL2_FOUND)
        target_compile_definitions(simulate_robot_mujoco PRIVATE USE_SDL_GAMEPAD)
        if(TARGET SDL2::SDL2)
            target_link_libraries(simulate_robot_mujoco PRIVATE SDL2::SDL2)
        else()
            target_include_directories(simulate_robot_mujoco PRIVATE ${SDL2_INCLUDE_DIRS})
            target_link_libraries(simulate_robot_mujoco PRIVATE ${SDL2_LIBRARIES})
        endif()
    else()
        color_message(STATUS yellow "[INFO] SDL2 not found, computer gamepad support is disabled")
    endif()
endif()

if(USE_LOCALMOCAP)
    add_policy_exec(web_gateway exec/)
    add_policy_exec(publisher_localMocapMsg exec/local_mocap/)
    add_policy_exec(subscriber_drawMocapMsg exec/local_mocap/)
endif()

##################### Install and CPack rules #####################
include(InstallRules)
# include(CPackConfig)

