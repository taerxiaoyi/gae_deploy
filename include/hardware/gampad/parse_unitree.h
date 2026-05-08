#pragma once

#include "hardware/common_gamepad.h"
#include "hardware/gampad/unitree_gamepad.h"

inline void parseUnitree(const uint8_t* buf, size_t len, CommonGamepad& out)
{
    unitree::common::REMOTE_DATA_RX rx;
    memcpy(rx.buff, buf, len);

    unitree::common::Gamepad ug;
    ug.update(rx.RF_RX);

    // Axes
    out.raw_lx = ug.lx;
    out.raw_ly = ug.ly;
    out.raw_rx = ug.rx;
    out.raw_ry = ug.ry;
    out.raw_lt = ug.l2;
    out.raw_rt = 0.f;

    // Common Buttons
    out.A.update(ug.A.pressed);
    out.B.update(ug.B.pressed);
    out.X.update(ug.X.pressed);
    out.Y.update(ug.Y.pressed);
    out.up.update(ug.up.pressed);
    out.down.update(ug.down.pressed);
    out.left.update(ug.left.pressed);
    out.right.update(ug.right.pressed);
    out.LB.update(ug.L1.pressed);
    out.RB.update(ug.R1.pressed);
    out.LT.update(ug.L2.pressed);
    out.RT.update(ug.R2.pressed);
    out.start.update(ug.start.pressed);
    out.back.update(ug.select.pressed);

    out.L1.update(ug.L1.pressed);
    out.R1.update(ug.R1.pressed);
    out.L2.update(ug.L2.pressed);
    out.R2.update(ug.R2.pressed);
    out.select.update(ug.select.pressed);

    // custom
    out.moveto_default_pos_btn.update( ug.start.pressed );  
    out.start_policy_btn.update( ug.A.pressed );  
    out.hold_position_mode_btn.update( ug.X.pressed );  
    out.emergency_btn.update( ug.select.pressed );  
    out.cmd_reset_btn.update( ug.B.pressed );  
    out.cycle_task_btn.update( ug.Y.pressed );  
}

