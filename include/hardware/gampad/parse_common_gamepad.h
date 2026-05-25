#pragma once

#include "hardware/common_gamepad.h"
#include "hardware/common_gamepad_wireless_codec.h"

inline void parseCommonGamepad(const uint8_t* buf, size_t len, CommonGamepad& out)
{   
    CommonGamepad cg;
    common_gamepad_wireless::unpackWirelessRemoteToCommonGamepad(buf, cg);

    // Axes
    out.raw_lx = cg.lx;
    out.raw_ly = cg.ly;
    out.raw_rx = cg.rx;
    out.raw_ry = cg.ry;
    out.lt     = cg.lt;
    out.rt     = cg.rt;

    // Common Buttons
    out.A.update(cg.A.pressed);
    out.B.update(cg.B.pressed);
    out.X.update(cg.X.pressed);
    out.Y.update(cg.Y.pressed);
    out.up.update(cg.up.pressed);
    out.down.update(cg.down.pressed);
    out.left.update(cg.left.pressed);
    out.right.update(cg.right.pressed);
    out.LB.update(cg.LB.pressed);
    out.RB.update(cg.RB.pressed);
    out.LT.update(cg.LT.pressed);
    out.RT.update(cg.RT.pressed);
    out.start.update(cg.start.pressed);
    out.back.update(cg.select.pressed);

    out.L1.update(cg.LB.pressed);
    out.R1.update(cg.RB.pressed);
    out.L2.update(cg.LT.pressed);
    out.R2.update(cg.RT.pressed);
    out.select.update(cg.select.pressed);

    // custom
    out.moveto_default_pos_btn.update( cg.start.pressed );  
    out.start_policy_btn.update( cg.A.pressed );  
    out.hold_position_mode_btn.update( cg.X.pressed );  
    out.emergency_btn.update( cg.select.pressed );  
    out.cmd_reset_btn.update( cg.B.pressed );  
    out.cycle_task_btn.update( cg.Y.pressed );  
}

