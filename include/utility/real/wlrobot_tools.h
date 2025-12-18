// utility/real/wlrobot_tools.h
#pragma once

#include <cstdint>
// wlrobot
// DDS
#include <wlrobot2/robot/channel/channel_publisher.hpp>
#include <wlrobot2/robot/channel/channel_subscriber.hpp>

// IDL
#include <wlrobot2/idl/hg/IMUState_.hpp>
#include <wlrobot2/idl/hg/LowCmd_.hpp>
#include <wlrobot2/idl/hg/LowState_.hpp>

using namespace wlrobot::robot;
using namespace agile::msg::dds_;

#define MOTOR_MAX 7
#define SENSOR_MAX 9

enum class Mode {
  PR = 0,  // Series Control for Ptich/Roll Joints
  AB = 1   // Parallel Control for A/B Joints
};

namespace wlrobot_tools {
    void init_cmd_hg(LowCmd_& cmd, uint8_t mode_machine, Mode mode_pr);
}