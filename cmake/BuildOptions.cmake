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

# ENCRYPTION switch
option(ENCRYPTION "Enable Encryption build mode" OFF)
if(ENCRYPTION)
    color_message(STATUS cyan "[INFO] Encryption build mode enabled")
    set(USE_ENCRYPTION ON CACHE BOOL "Enable Encryption" FORCE)
else()
    color_message(STATUS yellow "[INFO] Encryption build mode disabled (enable with -DENCRYPTION=ON)")
endif()

# RELEASE switch
option(RELEASE "Enable Release build mode" OFF)
if(RELEASE)
    color_message(STATUS cyan "[INFO] Release build mode enabled")
    set(USE_RELEASE ON CACHE BOOL "Enable Release" FORCE)
else()
    color_message(STATUS yellow "[INFO] Release build mode disabled (enable with -DRELEASE=ON)")
endif()

# WEBCTRL switch
option(WEBCTRL "Enable WebCtrl build mode" OFF)
if(WEBCTRL)
    color_message(STATUS cyan "[INFO] WebCtrl build mode enabled")
    set(USE_WEBCTRL ON CACHE BOOL "Enable WebCtrl" FORCE)
    set(USE_BODYPOSE ON)
    set(USE_MUJOCO ON)
else()
    color_message(STATUS yellow "[INFO] WebCtrl build mode disabled (enable with -DWEBCTRL=ON)")
endif()

# MUJOCO switch
option(MUJOCO "Enable Mujoco build mode" OFF)
if(MUJOCO)
    color_message(STATUS cyan "[INFO] Mujoco build mode enabled")
    set(USE_GLFW ON)
    set(USE_MUJOCO ON)
else()
    color_message(STATUS yellow "[INFO] Mujoco build mode disabled (enable with -DMUJOCO=ON)")
endif()

# TORCH switch
option(TORCH "Enable TORCH build mode" OFF)
if(TORCH)
    color_message(STATUS cyan "[INFO] TORCH build mode enabled")
    set(USE_TORCH ON)
else()
    color_message(STATUS yellow "[INFO] TORCH build mode disabled (enable with -DTORCH=ON)")
endif()

# OPENVINO switch
option(OPENVINO "Enable OPENVINO build mode" OFF)
if(OPENVINO)
    color_message(STATUS cyan "[INFO] OPENVINO build mode enabled")
    set(USE_OPENVINO ON)
else()
    color_message(STATUS yellow "[INFO] OPENVINO build mode disabled (enable with -DOPENVINO=ON)")
endif()

# HANDTEST switch
option(HANDTEST "Enable HANDTEST case mode" OFF)
if(HANDTEST)
    color_message(STATUS cyan "[INFO] HANDTEST case build mode enabled")
    set(USE_HANDTEST ON)
else()
    color_message(STATUS yellow "[INFO] HANDTEST case build mode disabled (enable with -DHANDTEST=ON)")
endif()

# LOWSTATETEST switch
option(LOWSTATETEST "Enable LOWSTATETEST case build mode" OFF)
if(LOWSTATETEST)
    color_message(STATUS cyan "[INFO] LOWSTATETEST case build mode enabled")
    set(USE_LOWSTATETEST ON)
else()
    color_message(STATUS yellow "[INFO] LOWSTATETEST case build mode disabled (enable with -DLOWSTATETEST=ON)")
endif()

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
