// utility/real/green_tools.h
#pragma once

#include <cstdint>
// using Unitree channel
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>

// Sber IDL
#include <sber/idl/hal2/IMU_.hpp>
#include <sber/idl/hal2/RobotCommand35_.hpp>
#include <sber/idl/hal2/RobotState_.hpp>

using namespace unitree::robot;
using IMUState_ = hal2_interfaces::msg::dds_::IMU_;
using LowCmd_   = hal2_interfaces::msg::dds_::RobotCommand35_;
using LowState_ = hal2_interfaces::msg::dds_::RobotState_;

#define COMMAND_SLOTS 35
#define DEFAULT_KP 50.0
#define DEFAULT_KD 2.0
namespace green_tools {
  void init_cmd_hg(LowCmd_& cmd, uint8_t mode_machine);
}