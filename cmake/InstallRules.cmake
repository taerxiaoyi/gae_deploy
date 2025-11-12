# install executable file
install(TARGETS 
    g1
    publisher_dds
    subscriber_class
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)

# copy necessary lib dependencies
if(USE_MUJOCO)
install(DIRECTORY
    ${CMAKE_SOURCE_DIR}/library/robot_shared/library/mujoco/lib/${CURRENT_PLATFORM}/
    DESTINATION ${CMAKE_INSTALL_LIBDIR}
    FILES_MATCHING PATTERN "*.so*" PATTERN "*.dylib"
)
endif()

if(USE_CYCLONEDDS)
install(DIRECTORY
    ${CMAKE_SOURCE_DIR}/library/robot_shared/library/unitree_sdk2/thirdparty/lib/${CMAKE_SYSTEM_PROCESSOR}/
    DESTINATION ${CMAKE_INSTALL_LIBDIR}
    FILES_MATCHING PATTERN "*.so*" PATTERN "*.dylib"
)
endif()

# copy config and resources
if(EXISTS ${CMAKE_SOURCE_DIR}/config)
    install(DIRECTORY
        ${CMAKE_SOURCE_DIR}/config/
        DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}/config
    )
endif()

# === copy resources/policies/g1 目录到安装路径 ===
if(EXISTS ${CMAKE_SOURCE_DIR}/resources/policies/g1)
    install(
        DIRECTORY ${CMAKE_SOURCE_DIR}/resources/policies/g1/
        DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}/resources/policies/g1
    )
endif()

if (USE_MUJOCO)
    if (EXISTS ${CMAKE_SOURCE_DIR}/resources/robots/g1)
        install(
            DIRECTORY ${CMAKE_SOURCE_DIR}/resources/robots/g1/
            DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}/resources/robots/g1
        )
    endif()

    if (EXISTS ${CMAKE_SOURCE_DIR}/resources/robots/g1_description)
        install(
            DIRECTORY ${CMAKE_SOURCE_DIR}/resources/robots/g1_description/
            DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}/resources/robots/g1_description
        )
    endif()
endif()

if(EXISTS ${CMAKE_SOURCE_DIR}/setup)
    install(DIRECTORY
        ${CMAKE_SOURCE_DIR}/setup/
        DESTINATION .
        USE_SOURCE_PERMISSIONS
    )
endif()

# ==========================================================
# === 生成版本信息文件 version_info.txt ===
# ==========================================================

set(VERSION_FILE "${CMAKE_BINARY_DIR}/version_info.txt")
string(TIMESTAMP BUILD_TIME "%Y-%m-%d")
set(SYSTEM_ARCH "${CMAKE_SYSTEM_PROCESSOR}")
set(COMPANY_NAME "WestLake Robotics")

if(DEFINED ENV{CUDA_PATH} AND EXISTS "$ENV{CUDA_PATH}/version.txt")
    file(READ "$ENV{CUDA_PATH}/version.txt" CUDA_VERSION_STR)
    string(REGEX MATCH "([0-9]+\\.[0-9]+)" CUDA_VERSION "${CUDA_VERSION_STR}")
else()
    set(CUDA_VERSION "unknown")
endif()

if(DEFINED NVINFER_MAJOR)
    set(TRT_VERSION_MAJOR ${NVINFER_MAJOR})
else()
    set(TRT_VERSION_MAJOR "unknown")
endif()
set(TRT_VERSION_MINOR "x")

set(TRT_VERSION "${TRT_VERSION_MAJOR}.${TRT_VERSION_MINOR}")

set(PROJECT_VERSION "v1.0.0")

# 写入 version_info.txt
file(WRITE ${VERSION_FILE} "============================================\n")
file(APPEND ${VERSION_FILE} "📦 Build Version Info\n")
file(APPEND ${VERSION_FILE} "============================================\n")
file(APPEND ${VERSION_FILE} "Company:        ${COMPANY_NAME}\n")
file(APPEND ${VERSION_FILE} "Project:        ${PROJECT_NAME}\n")
file(APPEND ${VERSION_FILE} "Version:        ${PROJECT_VERSION}\n")
file(APPEND ${VERSION_FILE} "Build Time:     ${BUILD_TIME}\n")
file(APPEND ${VERSION_FILE} "System Arch:    ${SYSTEM_ARCH}\n")
file(APPEND ${VERSION_FILE} "--------------------------------------------\n")
file(APPEND ${VERSION_FILE} "CUDA Version:   ${CUDA_VERSION}\n")
file(APPEND ${VERSION_FILE} "TensorRT Ver.:  ${TRT_VERSION}\n")
file(APPEND ${VERSION_FILE} "============================================\n")

install(FILES ${VERSION_FILE}
    DESTINATION .
)

