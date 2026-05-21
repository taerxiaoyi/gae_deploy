#pragma once

#include "hardware/common_gamepad.h"
#include "hardware/common_gamepad_wireless_codec.h"

inline void parseCommonGamepad(const uint8_t* buf, size_t len, CommonGamepad& out)
{
    common_gamepad_wireless::unpackWirelessRemoteToCommonGamepad(buf, out);
    // Axes
    out.raw_lx = out.lx;
    out.raw_ly = out.ly;
    out.raw_rx = out.rx;
    out.raw_ry = out.ry;
    out.raw_lt = out.raw_lt;
    out.raw_rt = out.raw_rt;

    // Common Buttons
    out.L1.update(out.L1.pressed);
    out.R1.update(out.R1.pressed);
    out.L2.update(out.L2.pressed);
    out.R2.update(out.R2.pressed);
    out.select.update(out.select.pressed);

    // custom
    out.moveto_default_pos_btn.update( out.start.pressed );  
    out.start_policy_btn.update( out.A.pressed );  
    out.hold_position_mode_btn.update( out.X.pressed );  
    out.emergency_btn.update( out.select.pressed );  
    out.cmd_reset_btn.update( out.B.pressed );  
    out.cycle_task_btn.update( out.Y.pressed );  
}

