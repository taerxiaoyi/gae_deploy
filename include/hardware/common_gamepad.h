#pragma once

#include <cstring>

struct CommonButton {
    bool pressed = false;
    bool on_press = false;
    bool on_release = false;

    inline void update(bool state) {
        on_press   = (state && !pressed);
        on_release = (!state && pressed);
        pressed = state;
    }
};

struct CommonGamepad {
    // Joysticks
    float lx = 0.f;
    float ly = 0.f;
    float rx = 0.f;
    float ry = 0.f;

    // Triggers (Axis)
    float lt = 0.f;
    float rt = 0.f;

    // Buttons
    CommonButton A, B, X, Y;
    CommonButton L1, R1;
    CommonButton L2btn, R2btn;
    CommonButton start, select;
    CommonButton up, down, left, right;

    // Custom btn
    CommonButton emergency_btn;
    CommonButton moveto_default_pos_btn;
    CommonButton start_policy_btn;
    CommonButton hold_position_mode_btn;
    CommonButton cmd_reset_btn;
};

