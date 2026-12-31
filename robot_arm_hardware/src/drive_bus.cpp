#include "robot_arm_hardware/drive_bus.hpp"

namespace robot_arm_hardware
{

DriveState driveState(uint16_t s)
{
  if ((s & 0x4F) == 0x08 || (s & 0x4F) == 0x0F) {return DriveState::Fault;}
  if ((s & 0x4F) == 0x40) {return DriveState::Disabled;}
  switch (s & 0x6F) {
    case 0x21: return DriveState::Ready;
    case 0x23: return DriveState::SwitchedOn;
    case 0x27: return DriveState::Enabled;
    default: return DriveState::NotReady;  // includes quick stop
  }
}

uint16_t controlTowardsEnabled(DriveState state)
{
  switch (state) {
    case DriveState::Fault: return 0x80;       // fault reset
    case DriveState::Disabled: return 0x06;    // shutdown -> ready
    case DriveState::Ready: return 0x07;       // switch on
    case DriveState::SwitchedOn:
    case DriveState::Enabled: return 0x0F;     // enable operation
    default: return 0x00;
  }
}

}  // namespace robot_arm_hardware
