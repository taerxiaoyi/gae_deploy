#pragma once

#include <cstring>
#include <cmath>

struct CommonButton {
    bool pressed    = false;
    bool on_press   = false;
    bool on_release = false;

    inline void update(bool state) {
        on_press   = (state && !pressed);
        on_release = (!state && pressed);
        pressed    = state;
    }
};

struct CommonGamepad {
    float smooth    = 0.15f;
    float dead_zone = 0.02f;

    float raw_lx    = 0.f;
    float raw_ly    = 0.f;
    float raw_rx    = 0.f;
    float raw_ry    = 0.f;
    float raw_lt    = 0.f;
    float raw_rt    = 0.f;
    
    // Joysticks
    float lx = 0.f; // left sticks
    float ly = 0.f;
    float rx = 0.f; // right sticks
    float ry = 0.f;
    // Triggers (Axis)
    float lt = 0.f; // left trigger
    float rt = 0.f; // right trigger

    // Buttons
    CommonButton A, B, X, Y;
    CommonButton up, down, left, right;
    CommonButton LB, RB;
    CommonButton LT, RT;
    CommonButton start, back;

    // unitree related
    CommonButton L1, R1;
    CommonButton L2, R2;
    CommonButton select;

    // Custom btn
    CommonButton emergency_btn;
    CommonButton moveto_default_pos_btn;
    CommonButton start_policy_btn;
    CommonButton hold_position_mode_btn;
    CommonButton cmd_reset_btn;
    CommonButton cycle_task_btn;

    // Custom dds btn
    CommonButton mocap_cmd_emergency_btn;
    CommonButton mocap_cmd_moveto_default_pos_btn;
    CommonButton mocap_cmd_start_policy_btn;

    // filter update 
    inline void updateFilter() {
        auto filt = [&](float prev, float raw) {
            float v = (std::fabs(raw) < dead_zone) ? 0.f : raw;
            return prev * (1.f - smooth) + v * smooth;
        };

        lx = filt(lx, raw_lx);
        ly = filt(ly, raw_ly);
        rx = filt(rx, raw_rx);
        ry = filt(ry, raw_ry);
    }

    // emergency helper 
    inline void forceZero() {
        lx = ly = rx = ry = lt = rt = 0.f;
        raw_lx = raw_ly = raw_rx = raw_ry = raw_lt = raw_rt = 0.f;
    }
};

