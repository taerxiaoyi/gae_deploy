set(USE_UTILITY ON)
set(USE_EIGEN ON)
set(USE_CYCLONEDDS ON)
set(USE_UNITREESDK2 ON)
set(USE_CUSTOMCYCLONEDDSSDK ON)
set(USE_WLCYCLONEDDSSDK ON)
set(USE_YAML ON)

# Release related
set(USE_TORCH OFF)
set(USE_OPENVINO OFF)
set(USE_TENSORRT ON)
set(USE_ENCRYPTION OFF)
set(USE_RELEASE OFF)
set(USE_GLFW OFF)
set(USE_MUJOCO OFF)
set(USE_BODYPOSE OFF)
set(USE_WEBCTRL OFF)

# test case related
set(USE_HANDTEST OFF)
set(USE_LOWSTATETEST OFF)
set(USE_GIMBALTEST OFF)

function(register_build_option OPTION_NAME USE_VAR DESCRIPTION)
    option(${OPTION_NAME} "${DESCRIPTION}" OFF)

    if(${OPTION_NAME})
        color_message(STATUS cyan "[INFO] ${OPTION_NAME} enabled")
        set(${USE_VAR} ON PARENT_SCOPE)
    else()
        color_message(STATUS yellow "[INFO] ${OPTION_NAME} disabled (enable with -D${OPTION_NAME}=ON)")
        set(${USE_VAR} OFF PARENT_SCOPE)
    endif()
endfunction()

# Build Option switch
register_build_option(ENCRYPTION USE_ENCRYPTION "Enable Encryption build mode")
register_build_option(RELEASE USE_RELEASE "Enable Release build mode")
register_build_option(WEBCTRL USE_WEBCTRL "Enable WebCtrl build mode")
register_build_option(MUJOCO USE_MUJOCO "Enable Mujoco build mode")
if(WEBCTRL)
    set(USE_BODYPOSE ON)
    set(USE_MUJOCO ON)
    set(USE_GLFW ON)
endif()
if(MUJOCO)
    set(USE_GLFW ON)
endif()
register_build_option(TORCH USE_TORCH "Enable TORCH build mode")
register_build_option(OPENVINO USE_OPENVINO "Enable OPENVINO build mode")
register_build_option(HANDTEST USE_HANDTEST "Enable HANDTEST case mode")
register_build_option(LOWSTATETEST USE_LOWSTATETEST "Enable LOWSTATETEST case build mode")
register_build_option(GIMBALTEST USE_GIMBALTEST "Enable GIMBALTEST case mode")

##################### Auto Scan Func #####################
function(print_build_options)
    color_message(STATUS cyan "[INFO] ========== BUILD OPTIONS ===============")
    get_cmake_property(_vars VARIABLES)

    # ---------- OFF ----------
    foreach(_var ${_vars})
        if(_var MATCHES "^USE_")
            if(NOT ${_var})
                string(LENGTH "${_var}" _len)
                math(EXPR _pad "26 - ${_len}")
                string(REPEAT " " ${_pad} _space)
                color_message(STATUS yellow "[INFO]  ${_var}${_space}= OFF")
            endif()
        endif()
    endforeach()

    # ---------- ON ----------
    foreach(_var ${_vars})
        if(_var MATCHES "^USE_")
            if(${_var})
                string(LENGTH "${_var}" _len)
                math(EXPR _pad "26 - ${_len}")
                string(REPEAT " " ${_pad} _space)
                color_message(STATUS cyan "[INFO]  ${_var}${_space}= ON")
            endif()
        endif()
    endforeach()

    color_message(STATUS cyan "[INFO] ========================================")
endfunction()

# === Auto print ===
print_build_options()
