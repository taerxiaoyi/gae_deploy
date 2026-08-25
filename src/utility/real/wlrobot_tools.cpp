// utility/real/wlrobot_tools.h
#include "utility/real/wlrobot_tools.h"

namespace wlrobot_tools {
    const char* robotStateToString(RobotState state) {
        switch (state) {
            case RobotState::NONE_MODE:
                return "none_mode";
            case RobotState::INIT_MODE:
                return "init_mode";
            case RobotState::DISABLE_MODE:
                return "disable_mode";
            case RobotState::DAMP_MODE:
                return "damp_mode";
            case RobotState::ZERO_MODE:
                return "zero_mode";
            case RobotState::LOCO_MODE:
                return "loco_mode";
            case RobotState::GAE_MODE:
                return "gae_mode";
            case RobotState::DEBUG_MODE:
                return "debug_mode";
            case RobotState::ERROR_MODE:
                return "error_mode";
            case RobotState::MAINTAIN_MODE:
                return "maintain_mode";
            case RobotState::SQUAT_MODE:
                return "squat_mode";
        }
        return "unknown";
    }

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

