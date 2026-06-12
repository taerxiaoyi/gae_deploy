// utility/real/wlrobot_tools.h
#pragma once

#include <cstdint>
// wlrobot
// DDS
#include <wlrobot/robot/channel/channel_publisher.hpp>
#include <wlrobot/robot/channel/channel_subscriber.hpp>

// IDL
#include <wlrobot/idl/hg/IMUState_.hpp>
#include <wlrobot/idl/hg/LowCmd_.hpp>
#include <wlrobot/idl/hg/LowState_.hpp>
#include <wlrobot/idl/hg/Robotstate_.hpp>
#include <wlrobot/idl/hg/RobotstateSwitch_.hpp>

// hands
#include <wlrobot/idl/hg/HandCmd_.hpp>
#include <wlrobot/idl/hg/HandState_.hpp>

#include <wlrobot/idl/hg/BrainCoHandCmd_.hpp>
#include <wlrobot/idl/hg/BrainCoHandState_.hpp>

// head gimbal
#include <wlrobot/idl/hg/GimbalControl_.hpp>

using namespace wlrobot::robot;
using namespace agile::msg::dds_;

#define MOTOR_MAX 20

enum class Mode {
  PR = 0,  // Series Control for Ptich/Roll Joints
  AB = 1   // Parallel Control for A/B Joints
};

namespace wlrobot_tools {
  void init_cmd_hg(LowCmd_& cmd, uint8_t mode_machine, Mode mode_pr);
}