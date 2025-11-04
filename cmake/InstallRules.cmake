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

install(DIRECTORY
    ${CMAKE_SOURCE_DIR}/library/robot_shared/library/unitree_sdk2/thirdparty/lib/${CMAKE_SYSTEM_PROCESSOR}/
    DESTINATION ${CMAKE_INSTALL_LIBDIR}
    FILES_MATCHING PATTERN "*.so*" PATTERN "*.dylib"
)

# copy config and resources
if(EXISTS ${CMAKE_SOURCE_DIR}/config)
    install(DIRECTORY
        ${CMAKE_SOURCE_DIR}/config/
        DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}/config
    )
endif()

if(EXISTS ${CMAKE_SOURCE_DIR}/resources)
    install(DIRECTORY
        ${CMAKE_SOURCE_DIR}/resources/
        DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}/resources
    )
endif()

if(EXISTS ${CMAKE_SOURCE_DIR}/setup)
    install(DIRECTORY
        ${CMAKE_SOURCE_DIR}/setup/
        DESTINATION .
        USE_SOURCE_PERMISSIONS
    )
endif()