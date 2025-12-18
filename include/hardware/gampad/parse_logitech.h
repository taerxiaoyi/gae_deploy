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
    out.lx = lg.lx;
    out.ly = lg.ly;
    out.rx = lg.rx;
    out.ry = lg.ry;

    // Logitech triggers are digital: LT/RT (buttons)
    out.lt = 0.f;
    out.rt = 0.f;

    // Buttons
    out.A.update(lg.A.pressed);
    out.B.update(lg.B.pressed);
    out.X.update(lg.X.pressed);
    out.Y.update(lg.Y.pressed);

    out.L1.update(lg.LB.pressed);
    out.R1.update(lg.RB.pressed);
    out.L2btn.update(lg.LT.pressed);
    out.R2btn.update(lg.RT.pressed);

    out.start.update(lg.start.pressed);
    out.select.update(lg.back.pressed);

    out.up.update(lg.up.pressed);
    out.down.update(lg.down.pressed);
    out.left.update(lg.left.pressed);
    out.right.update(lg.right.pressed);

    out.emergency.update( lg.start.pressed && lg.back.pressed ); // 示例：同时按 start+back = emergency
}

