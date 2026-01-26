// utility/real/wlrobot_tools.h
#include "utility/real/wlrobot_tools.h"

namespace wlrobot_tools {
    void init_cmd_hg(LowCmd_& cmd, uint8_t mode_machine, Mode mode_pr) {
        cmd.mode_pr()      = static_cast<uint8_t>(mode_pr);
        cmd.mode_machine() = mode_machine;
        cmd.sequences()    = 1;
        
        // here should use num actions
        size_t size = cmd.motor_cmd().size();
        for (size_t i = 0; i < size; ++i) {
            cmd.motor_cmd()[i].mode() = 0x02;
            cmd.motor_cmd()[i].q() = 0;
            cmd.motor_cmd()[i].dq() = 0;
            cmd.motor_cmd()[i].kp() = 0;
            cmd.motor_cmd()[i].kd() = 0;
            cmd.motor_cmd()[i].tau() = 0;
        }
    }
}