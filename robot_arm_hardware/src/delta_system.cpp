// ros2_control system for the delta. Homes the arms on activation, so no controller can move them
// before that.
#include <atomic>
#include <chrono>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "hardware_interface/system_interface.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "robot_arm_hardware/delta_drive.hpp"
#include "std_msgs/msg/bool.hpp"

namespace robot_arm_hardware
{
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
using diagnostic_msgs::msg::DiagnosticStatus;
using std_msgs::msg::Bool;

class DeltaSystem : public hardware_interface::SystemInterface
{
public:
  CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override
  {
    if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
      return CallbackReturn::ERROR;
    }
    try {
      const auto geometry = delta_motion::loadGeometry(parameter("geometry_file"));
      const auto limits = delta_motion::loadLimits(parameter("geometry_file"));
      const auto config = loadConfig(parameter("drive_file"), geometry);
      names_ = {geometry.arm_names[0], geometry.arm_names[1], geometry.arm_names[2],
        geometry.tool_name};
      if (info_.joints.size() != kAxes) {throw std::runtime_error("expected 4 joints");}
      for (std::size_t i = 0; i < kAxes; ++i) {
        if (info_.joints[i].name != names_[i]) {
          throw std::runtime_error("joint " + info_.joints[i].name + " should be " + names_[i]);
        }
      }
      cycle_ = 1.0 / info_.rw_rate;
      if (parameter("mock") != "true") {
        throw std::runtime_error(
                "the EtherCAT connection is not implemented yet (see README); use mock:=true");
      }
      bus_ = std::make_unique<MockBus>(config, geometry, cycle_);
      drive_ = std::make_unique<DeltaDrive>(config, geometry, limits);
      use_io_ = parameter("vacuum_io") == "true";
    } catch (const std::exception & e) {
      RCLCPP_FATAL(get_logger(), "%s", e.what());
      return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    if (const auto error = bus_->open(); !error.empty()) {
      RCLCPP_FATAL(get_logger(), "%s", error.c_str());
      return CallbackReturn::ERROR;
    }
    const auto latched = rclcpp::QoS(1).transient_local();
    safety_ = get_node()->create_subscription<Bool>(
      "/safety/stop", latched, [this](const Bool & m) {stop_ = m.data;});
    status_ = std::make_unique<realtime_tools::RealtimePublisher<DiagnosticStatus>>(
      get_node()->create_publisher<DiagnosticStatus>("/hardware/status", latched));
    if (use_io_) {
      vacuum_ = get_node()->create_subscription<Bool>(
        "/vacuum/command", latched, [this](const Bool & m) {vacuum_on_ = m.data;});
      held_ = std::make_unique<realtime_tools::RealtimePublisher<Bool>>(
        get_node()->create_publisher<Bool>("/vacuum/part_held", 10));
    }
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    using Phase = DeltaDrive::Phase;
    Joints none = Joints::Zero();
    if (!bus_->exchange({}, inputs_)) {return CallbackReturn::ERROR;}
    drive_->start();
    auto phase = Phase::Off;
    auto next = std::chrono::steady_clock::now();
    while (drive_->phase() != Phase::Ready && rclcpp::ok()) {
      if (!bus_->exchange(drive_->update(inputs_, none, stop_, cycle_), inputs_)) {
        RCLCPP_FATAL(get_logger(), "drive bus lost during homing");
        drive_->switchOff();
        return CallbackReturn::ERROR;
      }
      if (drive_->phase() != phase) {
        phase = drive_->phase();
        RCLCPP_INFO(get_logger(), "%s", name(phase));
        publishStatus();
      }
      if (phase == Phase::Fault) {
        RCLCPP_FATAL(get_logger(), "homing failed: %s", drive_->message().c_str());
        bus_->exchange(drive_->update(inputs_, none, true, cycle_), inputs_);  // brakes on
        return CallbackReturn::ERROR;
      }
      next += std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(cycle_));
      std::this_thread::sleep_until(next);
    }
    last_ = drive_->position(inputs_);
    for (std::size_t i = 0; i < kAxes; ++i) {
      const double q = last_[static_cast<Eigen::Index>(i)];
      set_state(names_[i] + "/position", q);
      set_state(names_[i] + "/velocity", 0.0);
      set_command(names_[i] + "/position", q);
    }
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override {return switchOff();}
  CallbackReturn on_error(const rclcpp_lifecycle::State &) override {return switchOff();}
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override {return switchOff();}

  return_type read(const rclcpp::Time &, const rclcpp::Duration & period) override
  {
    if (drive_->phase() != DeltaDrive::Phase::Ready) {return return_type::OK;}
    const Joints q = drive_->position(inputs_);
    const double dt = period.seconds() > 0.0 ? period.seconds() : cycle_;
    for (std::size_t i = 0; i < kAxes; ++i) {
      const auto k = static_cast<Eigen::Index>(i);
      set_state(names_[i] + "/position", q[k]);
      set_state(names_[i] + "/velocity", (q[k] - last_[k]) / dt);
    }
    last_ = q;
    if (held_ && inputs_.part_held != was_held_) {
      Bool msg;
      msg.data = inputs_.part_held;
      if (held_->try_publish(msg)) {was_held_ = inputs_.part_held;}
    }
    return return_type::OK;
  }

  return_type write(const rclcpp::Time &, const rclcpp::Duration & period) override
  {
    if (drive_->phase() != DeltaDrive::Phase::Ready) {return return_type::OK;}
    Joints command;
    for (std::size_t i = 0; i < kAxes; ++i) {
      command[static_cast<Eigen::Index>(i)] = get_command(names_[i] + "/position");
    }
    // A late cycle must not look like a jump in the command, nor hide a real one.
    const double dt = std::clamp(period.seconds(), cycle_, 5.0 * cycle_);
    auto outputs = drive_->update(inputs_, command, stop_, dt);
    outputs.vacuum = vacuum_on_;
    const bool connected = bus_->exchange(outputs, inputs_);
    if (drive_->refusing() && !was_refusing_) {
      RCLCPP_ERROR(get_logger(), "command refused: %s", drive_->message().c_str());
    }
    if (drive_->refusing() != was_refusing_ || drive_->brakesOn() != brakes_were_on_) {
      publishStatus();
    }
    if (!connected || drive_->phase() == DeltaDrive::Phase::Fault) {
      RCLCPP_FATAL(
        get_logger(), "drives off, brakes on: %s",
        connected ? drive_->message().c_str() : "drive bus lost");
      publishStatus();
      return return_type::ERROR;
    }
    return return_type::OK;
  }

private:
  std::string parameter(const std::string & key) const
  {
    const auto it = info_.hardware_parameters.find(key);
    if (it == info_.hardware_parameters.end()) {
      throw std::runtime_error("missing hardware parameter " + key);
    }
    return it->second;
  }

  template<typename T = double>
  double get_command(const std::string & name) const {return SystemInterface::get_command<T>(name);}

  CallbackReturn switchOff()
  {
    drive_->switchOff();
    bus_->exchange(drive_->update(inputs_, Joints::Zero(), true, cycle_), inputs_);
    publishStatus();
    return CallbackReturn::SUCCESS;
  }

  void publishStatus()
  {
    if (!status_) {return;}
    was_refusing_ = drive_->refusing();
    brakes_were_on_ = drive_->brakesOn();
    DiagnosticStatus msg;
    msg.name = "delta";
    msg.message = name(drive_->phase());
    const bool fault = drive_->phase() == DeltaDrive::Phase::Fault;
    msg.level = fault ? DiagnosticStatus::ERROR :
      was_refusing_ ? DiagnosticStatus::WARN : DiagnosticStatus::OK;
    const auto add = [&msg](const char * key, const std::string & value) {
        msg.values.emplace_back();
        msg.values.back().key = key;
        msg.values.back().value = value;
      };
    add("homed", drive_->homed() ? "true" : "false");
    add("brakes_on", brakes_were_on_ ? "true" : "false");
    add("refused", was_refusing_ ? drive_->message() : "");
    status_->try_publish(msg);
  }

  std::unique_ptr<DriveBus> bus_;
  std::unique_ptr<DeltaDrive> drive_;
  std::array<std::string, kAxes> names_;
  Inputs inputs_;
  Joints last_{Joints::Zero()};
  double cycle_{0.001};
  bool use_io_{false};
  bool was_refusing_{false};
  bool brakes_were_on_{true};
  bool was_held_{false};
  std::atomic<bool> stop_{false};
  std::atomic<bool> vacuum_on_{false};
  rclcpp::Subscription<Bool>::SharedPtr safety_;
  rclcpp::Subscription<Bool>::SharedPtr vacuum_;
  std::unique_ptr<realtime_tools::RealtimePublisher<DiagnosticStatus>> status_;
  std::unique_ptr<realtime_tools::RealtimePublisher<Bool>> held_;
};

}  // namespace robot_arm_hardware

PLUGINLIB_EXPORT_CLASS(robot_arm_hardware::DeltaSystem, hardware_interface::SystemInterface)
