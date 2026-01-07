#pragma once
#include <cstdint>
#include <cstring>
#include <cmath>

namespace wlrobot {
namespace common {

typedef union {
    struct {
        uint8_t A      : 1;            // 按钮A 
        uint8_t B      : 1;            // 按钮B 
        uint8_t X      : 1;            // 按钮X 
        uint8_t Y      : 1;            // 按钮Y 
        uint8_t U      : 1;            // 按钮U (up)
        uint8_t D      : 1;            // 按钮D (down)
        uint8_t L      : 1;            // 按钮L (left)
        uint8_t R      : 1;            // 按钮R (right)
        uint8_t LB     : 1;            // 左上肩键
        uint8_t RB     : 1;            // 右上肩键
        uint8_t LT     : 1;            // 左下肩键
        uint8_t RT     : 1;            // 右下肩键
        uint8_t BACK   : 1;            // 选择键
        uint8_t START  : 1;            // 开始键
        uint8_t L3     : 1;            // 左摇杆下压
        uint8_t R3     : 1;            // 右摇杆下压
    } components;
    uint16_t value;
} logitech_state_u;


typedef struct {
    uint16_t mode;
    logitech_state_u buttons;
    float left_x;
    float left_y;
    float right_x;
    float right_y;
    uint8_t rsvd[20];
} logitech_data_t;


typedef union {
    logitech_data_t data;
    uint8_t raw[40];
} REMOTE_DATA_RX;  

class Button {
public:
    void update(bool state) {
        on_press   = (state && !pressed);
        on_release = (!state && pressed);
        pressed = state;
    }

    bool pressed   = false;
    bool on_press  = false;
    bool on_release = false;
};

class Gamepad {
public:
    Gamepad() {}

    void update(const logitech_data_t &src)
    {
        lx = lx * (1 - smooth) + (std::fabs(src.left_x) < dead_zone ? 0.0 : src.left_x) * smooth;
        ly = ly * (1 - smooth) + (std::fabs(src.left_y) < dead_zone ? 0.0 : src.left_y) * smooth;
        rx = rx * (1 - smooth) + (std::fabs(src.right_x) < dead_zone ? 0.0 : src.right_x) * smooth;
        ry = ry * (1 - smooth) + (std::fabs(src.right_y) < dead_zone ? 0.0 : src.right_y) * smooth;

        A.update(src.buttons.components.A);
        B.update(src.buttons.components.B);
        X.update(src.buttons.components.X);
        Y.update(src.buttons.components.Y);

        up.update(src.buttons.components.U);
        down.update(src.buttons.components.D);
        left.update(src.buttons.components.L);
        right.update(src.buttons.components.R);

        LB.update(src.buttons.components.LB);
        RB.update(src.buttons.components.RB);
        LT.update(src.buttons.components.LT);
        RT.update(src.buttons.components.RT);

        back.update(src.buttons.components.BACK);
        start.update(src.buttons.components.START);

        L3.update(src.buttons.components.L3);
        R3.update(src.buttons.components.R3);
    }

    float lx = 0, ly = 0;
    float rx = 0, ry = 0;

    float smooth = 0.03f;
    float dead_zone = 0.01f;

    Button A, B, X, Y;

    Button up, down, left, right;

    Button LB, RB;
    Button LT, RT;

    Button back, start;  
    Button L3, R3;

};

} // namespace common
} // namespace wlrobot

