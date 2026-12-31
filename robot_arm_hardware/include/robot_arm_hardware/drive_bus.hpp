// What the drives and the I/O exchange every cycle, independent of the field bus.
#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <string>

namespace robot_arm_hardware
{
constexpr std::size_t kAxes = 4;  // three arms, then the tool axis

struct AxisOutput
{
  uint16_t controlword{0};         // CiA 402 object 6040h
  int32_t target_position{0};      // 607Ah, encoder counts
  double max_torque{0.0};          // 6072h, Nm at the joint
  bool release_brake{false};
  bool arm_index{false};           // latch the position of the next index pulse
};

struct AxisInput
{
  uint16_t statusword{0};          // 6041h
  int32_t position{0};             // 6064h, encoder counts
  double torque{0.0};              // 6077h, Nm at the joint
  bool index_seen{false};
  int32_t index_position{0};
};

struct Outputs
{
  std::array<AxisOutput, kAxes> axes;
  bool vacuum{false};
};

struct Inputs
{
  std::array<AxisInput, kAxes> axes;
  bool part_held{false};
};

class DriveBus
{
public:
  virtual ~DriveBus() = default;
  /// Connect to all drives. Returns an error text, empty when it worked.
  virtual std::string open() = 0;
  /// One cycle: send outputs, return the newest inputs. False when communication was lost.
  virtual bool exchange(const Outputs & outputs, Inputs & inputs) = 0;
  virtual void close() = 0;
};

// CiA 402 state machine.
enum class DriveState {NotReady, Disabled, Ready, SwitchedOn, Enabled, Fault};
DriveState driveState(uint16_t statusword);
/// Controlword that takes the drive one step closer to Enabled.
uint16_t controlTowardsEnabled(DriveState state);

}  // namespace robot_arm_hardware
