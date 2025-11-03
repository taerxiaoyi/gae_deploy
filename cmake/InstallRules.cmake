# ======================================================
# === 安装可执行文件 ===
# ======================================================
install(TARGETS 
    g1
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)

# ======================================================
# === 安装依赖库 (.so/.dylib)
# ======================================================
install(DIRECTORY
    ${CMAKE_SOURCE_DIR}/library/robot_shared/library/mujoco/lib/${CURRENT_PLATFORM}/
    DESTINATION ${CMAKE_INSTALL_LIBDIR}
    FILES_MATCHING PATTERN "*.so*" PATTERN "*.dylib"
)

install(DIRECTORY
    ${CMAKE_SOURCE_DIR}/library/robot_shared/library/unitree_sdk2/thirdparty/lib/${CMAKE_SYSTEM_PROCESSOR}/
    DESTINATION ${CMAKE_INSTALL_LIBDIR}
    FILES_MATCHING PATTERN "*.so*" PATTERN "*.dylib"
)

# ======================================================
# === 安装运行时配置与资源文件 (config + resources)
# ======================================================

# config/
if(EXISTS ${CMAKE_SOURCE_DIR}/config)
    install(DIRECTORY
        ${CMAKE_SOURCE_DIR}/config/
        DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}/config
    )
endif()

# resources/
if(EXISTS ${CMAKE_SOURCE_DIR}/resources)
    install(DIRECTORY
        ${CMAKE_SOURCE_DIR}/resources/
        DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}/resources
    )
endif()
