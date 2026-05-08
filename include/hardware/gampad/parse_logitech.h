#pragma once

#include "hardware/common_gamepad.h"
#include "hardware/gampad/logitech_gamepad.h"

inline void parseLogitech(const uint8_t* buf, size_t len, CommonGamepad& out)
{
    wlrobot::common::REMOTE_DATA_RX rx;
    memcpy(rx.raw, buf, len);

    wlrobot::common::Gamepad lg;
    lg.update(rx.data);

    // Axes
    out.raw_lx = lg.lx;
    out.raw_ly = lg.ly;
    out.raw_rx = lg.rx;
    out.raw_ry = lg.ry;

    // Logitech triggers are digital: LT/RT (buttons)
    out.lt = 0.f;
    out.rt = 0.f;

    // Common Buttons
    out.A.update(lg.A.pressed);
    out.B.update(lg.B.pressed);
    out.X.update(lg.X.pressed);
    out.Y.update(lg.Y.pressed);
    out.up.update(lg.up.pressed);
    out.down.update(lg.down.pressed);
    out.left.update(lg.left.pressed);
    out.right.update(lg.right.pressed);
    out.LB.update(lg.LB.pressed);
    out.RB.update(lg.RB.pressed);
    out.LT.update(lg.LT.pressed);
    out.RT.update(lg.RT.pressed);
    out.start.update(lg.start.pressed);
    out.back.update(lg.back.pressed);

    out.L1.update(lg.LB.pressed);
    out.R1.update(lg.RB.pressed);
    out.L2.update(lg.LT.pressed);
    out.R2.update(lg.RT.pressed);
    out.select.update(lg.back.pressed);

    // custom
    out.moveto_default_pos_btn.update( lg.start.pressed );  
    out.start_policy_btn.update( lg.A.pressed );  
    out.hold_position_mode_btn.update( lg.X.pressed );  
    out.emergency_btn.update( lg.back.pressed );  
    out.cmd_reset_btn.update( lg.B.pressed );  
    out.cycle_task_btn.update( lg.Y.pressed );  
}

