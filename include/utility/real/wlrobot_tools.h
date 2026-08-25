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

// Robot state enum
enum class RobotState : uint8_t {
  NONE_MODE           = 0x00,  
  INIT_MODE           = 0x01,  // 初始化模式
  DISABLE_MODE        = 0x02,  // 零力矩模式
  DAMP_MODE           = 0x03,  // 阻尼模式
  ZERO_MODE           = 0x04,  // 回零模式
  LOCO_MODE           = 0x05,  // 运控模式
  GAE_MODE            = 0x06,  // GAE模式
  DEBUG_MODE          = 0x07,  // 调试模式
  ERROR_MODE          = 0x08,  // 故障模式
  MAINTAIN_MODE       = 0x09,  // 维护模式（升级，校正，产检等，暂不使用）
  SQUAT_MODE          = 0x0A   // 半蹲模式（可能不使用）
};

namespace wlrobot_tools {
  void init_cmd_hg(LowCmd_& cmd, uint8_t mode_machine, Mode mode_pr);
  const char* robotStateToString(RobotState state);
}