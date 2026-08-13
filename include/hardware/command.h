#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace hardware {

enum class Command : std::uint8_t {
  MoveToReadyPose,
  StartPolicy,
  EmergencyStop,

  // webctrl related
  KillProgram,
  ZeroStop,
  CrouchStop,
};

// The command registry is separate from the enum so no artificial Count value
// becomes part of the command protocol.
inline constexpr std::array<Command, 6> kCommands{
  Command::MoveToReadyPose,
  Command::StartPolicy,
  Command::EmergencyStop,

  Command::KillProgram,
  Command::ZeroStop,
  Command::CrouchStop,
};

constexpr std::size_t commandIndex(Command command) noexcept {
  for (std::size_t index = 0; index < kCommands.size(); ++index) {
    if (kCommands[index] == command) return index;
  }
  return kCommands.size();
};

enum class CommandSource : std::uint8_t {
  GamePad,
  Mocap,
  WebCtrl,
  HTTP,
};

}  // namespace hardware

