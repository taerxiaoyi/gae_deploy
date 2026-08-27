// utility/tools.h
#include "utility/real/green_tools.h"

namespace green_tools {
    void init_cmd_hg(LowCmd_& cmd, uint8_t mode_machine) {
        cmd.mode() = mode_machine;

        for (auto& motor_cmd : cmd.cmd()) {
            motor_cmd.position() = 0.0f;
            motor_cmd.velocity() = 0.0f;
            motor_cmd.torque()   = 0.0f;
            motor_cmd.kp()       = 0.0f;
            motor_cmd.kd()       = 0.0f;
        }
    };
}