##################### Install executable file #####################
install(TARGETS 
    g1
    publisher_MocapUEMsg
    subscriber_MocapUEMsg
    publisher_MocapUEHandMsg
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)

if(USE_LOCALMOCAP)
    install(TARGETS
        web_gateway
        publisher_localMocapMsg
        RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    )
endif()

if(USE_WEBCTRL)
    install(TARGETS
        switch_model
        subscriber_client
        publisher_client
        RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    )
endif()

if(USE_GLFW AND USE_MUJOCO)
    install(TARGETS
        simulate_robot_mujoco
        RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    )
endif()

if (USE_JOINTTEST)
    install(TARGETS 
        joint_manipulation
        RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    )
endif()

##################### Copy necessary lib dependencies #####################
if(USE_MUJOCO)
    install(DIRECTORY
        ${CMAKE_SOURCE_DIR}/library/robot_shared/library/mujoco/lib/${CURRENT_PLATFORM}/
        DESTINATION ${CMAKE_INSTALL_LIBDIR}
        FILES_MATCHING PATTERN "*.so*" PATTERN "*.dylib"
    )
endif()

if(USE_GLFW)
    install(DIRECTORY
        ${CMAKE_SOURCE_DIR}/library/robot_shared/library/glfw/lib/${CURRENT_PLATFORM}/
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

##################### Copy config #####################
if(EXISTS ${CMAKE_SOURCE_DIR}/config)
    install(DIRECTORY
        ${CMAKE_SOURCE_DIR}/config/
        DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}/config
    )
endif()

##################### Copy policies #####################
if(EXISTS ${CMAKE_SOURCE_DIR}/resources/policies/g1)
    install(
        DIRECTORY ${CMAKE_SOURCE_DIR}/resources/policies/g1/
        DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}/resources/policies/g1
    )
endif()

if(EXISTS ${CMAKE_SOURCE_DIR}/resources/policies/o1)
    install(
        DIRECTORY ${CMAKE_SOURCE_DIR}/resources/policies/o1/
        DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}/resources/policies/o1
    )
endif()

if(EXISTS ${CMAKE_SOURCE_DIR}/resources/policies/pm01)
    install(
        DIRECTORY ${CMAKE_SOURCE_DIR}/resources/policies/pm01/
        DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}/resources/policies/pm01
    )
endif()

if(EXISTS ${CMAKE_SOURCE_DIR}/resources/policies/green)
    install(
        DIRECTORY ${CMAKE_SOURCE_DIR}/resources/policies/green/
        DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}/resources/policies/green
    )
endif()

##################### Copy robots xml #####################
if (USE_MUJOCO)
    if (EXISTS ${CMAKE_SOURCE_DIR}/resources/robots/hands)
        install(
            DIRECTORY ${CMAKE_SOURCE_DIR}/resources/robots/hands/
            DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}/resources/robots/hands
        )
    endif()

    if (EXISTS ${CMAKE_SOURCE_DIR}/resources/robots/g1)
        install(
            DIRECTORY ${CMAKE_SOURCE_DIR}/resources/robots/g1/
            DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}/resources/robots/g1
        )
    endif()

    if (EXISTS ${CMAKE_SOURCE_DIR}/resources/robots/o1)
        install(
            DIRECTORY ${CMAKE_SOURCE_DIR}/resources/robots/o1/
            DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}/resources/robots/o1
        )
    endif()

    if (EXISTS ${CMAKE_SOURCE_DIR}/resources/robots/pm01)
        install(
            DIRECTORY ${CMAKE_SOURCE_DIR}/resources/robots/pm01/
            DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}/resources/robots/pm01
        )
    endif()

    if (EXISTS ${CMAKE_SOURCE_DIR}/resources/robots/green)
        install(
            DIRECTORY ${CMAKE_SOURCE_DIR}/resources/robots/green/
            DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}/resources/robots/green
        )
    endif()
endif()

if (USE_LOCALMOCAP)
    if (EXISTS ${CMAKE_SOURCE_DIR}/resources/local_mocap_data)
        install(
            DIRECTORY ${CMAKE_SOURCE_DIR}/resources/local_mocap_data/
            DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}/resources/local_mocap_data
        )
    endif()

    if(EXISTS ${CMAKE_SOURCE_DIR}/web)
        install(DIRECTORY
            ${CMAKE_SOURCE_DIR}/web/
            DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}/web
        )
    endif()
endif()

##################### Copy Setup folder #####################
if(EXISTS ${CMAKE_SOURCE_DIR}/setup)
    install(DIRECTORY
        ${CMAKE_SOURCE_DIR}/setup/
        DESTINATION .
        USE_SOURCE_PERMISSIONS
    )
endif()

##################### Generate Version Info txt #####################
set(VERSION_FILE "${CMAKE_BINARY_DIR}/version_info.txt")
string(TIMESTAMP BUILD_TIME "%Y-%m-%d")
set(SYSTEM_ARCH "${CMAKE_SYSTEM_PROCESSOR}")
set(COMPANY_NAME "WestLake Robotics")

if(DEFINED NVINFER_MAJOR)
    set(TRT_VERSION_MAJOR ${NVINFER_MAJOR})
else()
    set(TRT_VERSION_MAJOR "unknown")
endif()
set(TRT_VERSION_MINOR "x")

set(TRT_VERSION "${TRT_VERSION_MAJOR}.${TRT_VERSION_MINOR}")

# 写入 version_info.txt
file(WRITE ${VERSION_FILE} "============================================\n")
file(APPEND ${VERSION_FILE} "Build Version Info\n")
file(APPEND ${VERSION_FILE} "============================================\n")
file(APPEND ${VERSION_FILE} "Company:        ${COMPANY_NAME}\n")
file(APPEND ${VERSION_FILE} "Project:        ${PROJECT_NAME}\n")
file(APPEND ${VERSION_FILE} "Version:        ${policy_deploy_VERSION}\n")
file(APPEND ${VERSION_FILE} "Build Time:     ${BUILD_TIME}\n")
file(APPEND ${VERSION_FILE} "System Arch:    ${SYSTEM_ARCH}\n")
file(APPEND ${VERSION_FILE} "TensorRT Ver.:  ${TRT_VERSION}\n")
file(APPEND ${VERSION_FILE} "============================================\n")

install(FILES ${VERSION_FILE}
    DESTINATION .
)

