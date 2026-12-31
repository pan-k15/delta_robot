// Serves PickPlace: plans with the Planner and sends joint trajectories to the trajectory controller.
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include "delta_motion/planner.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "robot_interfaces/action/pick_place.hpp"
#include "robot_interfaces/msg/conveyor_state.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

namespace delta_motion
{
using PickPlace = robot_interfaces::action::PickPlace;
using GoalHandle = rclcpp_action::ServerGoalHandle<PickPlace>;
using Reason = robot_interfaces::msg::FailureReason;
using Phase = PickPlace::Feedback;
using std_msgs::msg::Bool;

namespace
{
double seconds(const builtin_interfaces::msg::Time & t) {return t.sec + t.nanosec * 1e-9;}

double yaw(const geometry_msgs::msg::Quaternion & q)
{
  double r, p, y;
  tf2::Matrix3x3(tf2::Quaternion(q.x, q.y, q.z, q.w)).getRPY(r, p, y);
  return y;
}

Eigen::Vector3d point(const geometry_msgs::msg::Point & p) {return {p.x, p.y, p.z};}

std::pair<uint8_t, const char *> describe(Failure f)
{
  switch (f) {
    case Failure::None: return {Reason::NONE, ""};
    case Failure::OutOfWorkspace: return {Reason::OUT_OF_WORKSPACE, "outside the work zone"};
    case Failure::JointLimit: return {Reason::JOINT_LIMIT, "joint limit"};
    case Failure::BallJointLimit: return {Reason::BALL_JOINT_LIMIT, "ball-joint limit"};
    case Failure::LeftZone: return {Reason::LEFT_ZONE, "item leaves the zone before the pick"};
    case Failure::PayloadTooHigh: return {Reason::PAYLOAD_TOO_HIGH, "too heavy for the cup"};
    case Failure::ItemTooSmall: return {Reason::ITEM_TOO_SMALL, "smaller than the cup"};
    default: return {Reason::CONTROLLER_ERROR, "no motion found within the limits"};
  }
}
}  // namespace

class MotionNode : public rclcpp::Node
{
public:
  MotionNode()
  : Node("delta_motion"),
    geometry_file_(declare_parameter<std::string>("geometry_file")),
    kin_(loadGeometry(geometry_file_)),
    limits_(loadLimits(geometry_file_)),
    set_(settings()),
    planner_(kin_, limits_, set_),
    base_frame_(declare_parameter<std::string>("base_frame", "base_link")),
    latency_(declare_parameter<double>("planning_latency", 0.012)),
    vacuum_lead_(declare_parameter<double>("vacuum_lead", 0.05)),
    max_error_(declare_parameter<double>("max_tracking_error", 0.15)),
    encoder_age_(declare_parameter<double>("max_encoder_age", 0.1))
  {
    const double heading = declare_parameter<double>("conveyor_direction", 0.0);
    belt_direction_ = {std::cos(heading), std::sin(heading)};
    group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    rclcpp::SubscriptionOptions options;
    options.callback_group = group_;
    trajectory_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(
      "arm_controller/joint_trajectory", 10);
    vacuum_ = create_publisher<Bool>("vacuum/command", rclcpp::QoS(1).transient_local());
    joints_ = create_subscription<sensor_msgs::msg::JointState>(
      "joint_states", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::JointState & m) {onJoints(m);}, options);
    encoder_ = create_subscription<robot_interfaces::msg::ConveyorState>(
      "conveyor/state", rclcpp::SensorDataQoS(),
      [this](const robot_interfaces::msg::ConveyorState & m) {
        const std::lock_guard lock(mutex_);
        belt_.add(seconds(m.header.stamp), m.position, m.speed);
      }, options);
    held_sub_ = create_subscription<Bool>(
      "vacuum/part_held", rclcpp::QoS(10), [this](const Bool & m) {held_ = m.data;}, options);
    safety_ = create_subscription<Bool>(
      "safety/stop", rclcpp::QoS(1).transient_local(), [this](const Bool & m) {
        const bool was_stopped = safety_stop_.exchange(m.data);
        if (m.data) {stopMotion();}
        if (was_stopped && !m.data) {setVacuum(false);}  // let go of an item held since the stop
      }, options);
    server_ = rclcpp_action::create_server<PickPlace>(
      this, "pick_place",
      [this](const auto &, const auto &) {
        return busy_ ? rclcpp_action::GoalResponse::REJECT :
               rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](const auto &) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](const std::shared_ptr<GoalHandle> handle) {
        busy_ = true;
        if (worker_.joinable()) {worker_.join();}
        worker_ = std::thread([this, handle] {execute(handle);});
      },
      rcl_action_server_get_default_options(), group_);
    RCLCPP_INFO(get_logger(), "largest payload %.2f kg", planner_.maxPayload());
  }

  ~MotionNode() override
  {
    if (worker_.joinable()) {worker_.join();}
  }

private:
  Settings settings()
  {
    Settings s;
    for (auto & [name, value] : std::initializer_list<std::pair<const char *, double &>>{
        {"max_speed", s.max_speed}, {"max_acceleration", s.max_acceleration},
        {"max_jerk", s.max_jerk}, {"lift", s.lift}, {"blend", s.blend},
        {"pick_dwell", s.pick_dwell}, {"place_dwell", s.place_dwell},
        {"zone_margin", s.zone_margin}, {"min_loaded_acceleration", s.min_loaded_acceleration},
        {"loaded_tool_acceleration", s.loaded_tool_acceleration}})
    {
      value = declare_parameter<double>(name, value);
    }
    return s;
  }

  double time() {return now().seconds();}

  void onJoints(const sensor_msgs::msg::JointState & msg)
  {
    const auto & g = kin_.geometry();
    Eigen::Vector4d q;
    for (int i = 0; i < 4; ++i) {
      const auto & name = i < 3 ? g.arm_names[static_cast<std::size_t>(i)] : g.tool_name;
      const auto it = std::find(msg.name.begin(), msg.name.end(), name);
      const auto n = static_cast<std::size_t>(it - msg.name.begin());
      if (it == msg.name.end() || n >= msg.position.size()) {return;}
      q[i] = msg.position[n];
    }
    const std::lock_guard lock(mutex_);
    measured_ = q;
    const double stamp = seconds(msg.header.stamp);
    if (motion_ && stamp >= motion_->begin()) {
      if (const auto j = planner_.toJoints(motion_->sample(stamp))) {
        tracking_error_ = (j->position - q).cwiseAbs().maxCoeff();
      }
    }
  }

  /// Follow a motion from its start time on.
  void send(const Motion & motion)
  {
    constexpr double step = 0.004;
    trajectory_msgs::msg::JointTrajectory msg;
    const double begin = appendCurrent(msg, motion.begin());
    const int n = std::max(1, static_cast<int>(std::ceil((motion.end() - motion.begin()) / step)));
    for (int i = 0; i <= n; ++i) {
      const double t = (motion.end() - motion.begin()) * i / n;
      append(msg, motion.sample(motion.begin() + t), motion.begin() - begin + t, i == n);
    }
    publish(msg, begin);
    motion_ = motion;
  }

  /// Add the current motion from just before now until a new one starts; returns the first time.
  /// The controller then has nothing to blend itself, which it does one control period off.
  double appendCurrent(trajectory_msgs::msg::JointTrajectory & msg, double until) const
  {
    constexpr double step = 0.002;
    const double begin = std::min(now().seconds(), until) - step;
    if (!motion_) {return until;}
    const int n = static_cast<int>(std::ceil((until - begin) / step - 1e-6));
    for (int i = 0; i < n; ++i) {
      const double t = (until - begin) * i / n;
      append(msg, motion_->sample(begin + t), t, false);
    }
    return begin;
  }

  void append(
    trajectory_msgs::msg::JointTrajectory & msg, const State & state, double t, bool last) const
  {
    const auto j = planner_.toJoints(state);
    if (!j) {return;}
    trajectory_msgs::msg::JointTrajectoryPoint p;
    for (int i = 0; i < 4; ++i) {
      p.positions.push_back(j->position[i]);
      p.velocities.push_back(last ? 0.0 : j->velocity[i]);
      p.accelerations.push_back(last ? 0.0 : j->acceleration[i]);
    }
    p.time_from_start = rclcpp::Duration::from_seconds(t);
    msg.points.push_back(p);
  }

  void publish(trajectory_msgs::msg::JointTrajectory & msg, double start)
  {
    const auto & g = kin_.geometry();
    msg.joint_names = {g.arm_names[0], g.arm_names[1], g.arm_names[2], g.tool_name};
    msg.header.stamp = rclcpp::Time(static_cast<int64_t>(start * 1e9), RCL_ROS_TIME);
    trajectory_->publish(msg);
  }

  /// Slow down to a standstill on the planned path.
  void stopMotion()
  {
    const std::lock_guard lock(mutex_);
    const double start = time() + 0.002;
    if (!motion_ || start >= motion_->end()) {return;}
    const Stop stop = planStop(planner_, limits_, *motion_, start, payload_);
    trajectory_msgs::msg::JointTrajectory msg;
    const double begin = appendCurrent(msg, start);
    for (std::size_t i = 0; i < stop.states.size(); ++i) {
      append(
        msg, stop.states[i], start - begin + stop.step * static_cast<double>(i),
        i + 1 == stop.states.size());
    }
    publish(msg, begin);
    State rest;
    rest.position = stop.states.back().position;
    rest.tool[0] = stop.states.back().tool[0];
    motion_ = Motion(rest, start + stop.duration());
    RCLCPP_WARN(get_logger(), "stopping within %.0f ms", stop.duration() * 1e3);
  }

  void setVacuum(bool on)
  {
    Bool msg;
    msg.data = on;
    vacuum_->publish(msg);
  }

  struct Abort {uint8_t code; std::string message;};

  static Abort abortFor(Failure f, const std::string & where)
  {
    const auto [code, text] = describe(f);
    return {code, where + ": " + text};
  }

  /// Sleep until a ROS time; throws Abort on a stop, cancel or tracking error.
  void waitUntil(double t, const std::shared_ptr<GoalHandle> & handle)
  {
    while (true) {
      if (safety_stop_) {throw Abort{Reason::SAFETY_STOP, "safety stop"};}
      if (!rclcpp::ok() || handle->is_canceling()) {throw Abort{Reason::CANCELED, "canceled"};}
      {
        const std::lock_guard lock(mutex_);
        if (tracking_error_ > max_error_) {
          throw Abort{Reason::CONTROLLER_ERROR, "arms do not follow the trajectory"};
        }
      }
      if (carrying_ && !held_) {dropped_ = true;}
      if (time() >= t) {return;}
      std::this_thread::sleep_for(std::chrono::microseconds(500));
    }
  }

  /// Where the next motion starts: on the current reference, or the measured pose if they differ.
  State startState(double t)
  {
    const std::lock_guard lock(mutex_);
    if (!measured_) {throw Abort{Reason::CONTROLLER_ERROR, "no joint states"};}
    if (motion_ && tracking_error_ < 0.01) {return motion_->sample(t);}
    if (motion_ && t < motion_->end()) {return motion_->sample(t);}
    State s;
    const auto tip = kin_.forward(measured_->head<3>());
    if (!tip) {throw Abort{Reason::CONTROLLER_ERROR, "arms are in an impossible pose"};}
    s.position = *tip;
    s.tool[0] = (*measured_)[3];
    motion_ = Motion(s, t);
    tracking_error_ = 0.0;
    return s;
  }

  /// Item position at time t and belt velocity.
  std::pair<Eigen::Vector3d, Eigen::Vector2d> itemAt(const PickPlace::Goal & goal, double t)
  {
    Eigen::Vector3d p = point(goal.pick_pose.pose.position);
    if (!goal.pick_on_moving_belt) {return {p, Eigen::Vector2d::Zero()};}
    const std::lock_guard lock(mutex_);
    const auto travel = belt_.travel(seconds(goal.pick_pose.header.stamp), t);
    if (!travel || !belt_.ready(t, encoder_age_)) {
      throw Abort{Reason::CONTROLLER_ERROR, "no encoder data for this item"};
    }
    p.head<2>() += belt_direction_ * *travel;
    return {p, belt_direction_ * belt_.speed()};
  }

  void execute(const std::shared_ptr<GoalHandle> & handle)
  {
    const double accepted = time();
    auto result = std::make_shared<PickPlace::Result>();
    try {
      result->cycle_time = run(handle, accepted) - accepted;
      result->success = true;
    } catch (const Abort & abort) {
      if (abort.code == Reason::CANCELED || abort.code == Reason::CONTROLLER_ERROR) {
        stopMotion();
      }
      if (abort.code == Reason::VACUUM_NOT_HELD || abort.code == Reason::ITEM_DROPPED) {
        setVacuum(false);
      }
      result->failure.code = abort.code;
      result->failure.message = abort.message;
      result->cycle_time = time() - accepted;
      RCLCPP_INFO(
        get_logger(), "%s: %s", handle->get_goal()->item_id.c_str(), abort.message.c_str());
    }
    carrying_ = false;
    {
      const std::lock_guard lock(mutex_);
      payload_ = 0.0;
      if (result->failure.code == Reason::CONTROLLER_ERROR) {
        motion_.reset();  // start again from the measured pose
        tracking_error_ = 0.0;
      }
    }
    busy_ = false;
    try {
      if (result->success) {
        handle->succeed(result);
      } else if (handle->is_canceling()) {
        handle->canceled(result);
      } else {
        handle->abort(result);
      }
    } catch (const std::exception & e) {  // the server is shutting down
      RCLCPP_WARN(get_logger(), "result not sent: %s", e.what());
    }
  }

  double run(const std::shared_ptr<GoalHandle> & handle, double accepted)
  {
    const auto & goal = *handle->get_goal();
    const auto phase = [&handle](uint8_t value) {
        auto feedback = std::make_shared<PickPlace::Feedback>();
        feedback->phase = value;
        handle->publish_feedback(feedback);
      };
    phase(Phase::PHASE_PLANNING);
    dropped_ = false;
    if (safety_stop_) {throw Abort{Reason::SAFETY_STOP, "safety stop is active"};}
    for (const auto * pose : {&goal.pick_pose, &goal.place_pose}) {
      if (pose->header.frame_id != base_frame_) {
        throw Abort{Reason::OUT_OF_WORKSPACE, "poses must be in " + base_frame_};
      }
    }
    if (const auto f = planner_.checkItem(goal.payload, goal.item_width); f != Failure::None) {
      throw abortFor(f, "item");
    }
    const double lift = goal.lift > 0.0 ? goal.lift : set_.lift;
    const Eigen::Vector3d target = point(goal.place_pose.pose.position);
    // Turn half the angle on the way to the pick, so that the tool axis stays far from its limits.
    const double turn = std::remainder(
      yaw(goal.place_pose.pose.orientation) - yaw(goal.pick_pose.pose.orientation), 2.0 * M_PI);

    // The place is planned before moving, so that a bad target is refused with the item still there.
    PlacePlan place;
    const auto plan_place = [&](const PickPlan & pick) {
        place = planner_.planPlace(
          pick.motion.sample(pick.leave), pick.leave, target, 0.5 * turn, lift, goal.payload);
        if (place.failure != Failure::None) {throw abortFor(place.failure, "place");}
      };
    const auto send_checked = [&](const Motion & motion) {
        const std::lock_guard lock(mutex_);
        if (!safety_stop_) {send(motion);}
      };
    double start = std::max(accepted, time()) + latency_;
    auto [item, belt] = itemAt(goal, start);
    PickPlan pick = planner_.planPick(startState(start), start, item, belt, -0.5 * turn, lift, false);
    if (pick.failure != Failure::None) {throw abortFor(pick.failure, "pick");}
    plan_place(pick);
    send_checked(pick.motion);
    phase(Phase::PHASE_APPROACH);

    if (goal.pick_on_moving_belt) {
      // Half way, correct for what the encoder measured since.
      waitUntil(0.5 * (pick.move_start + pick.descent_start) - latency_, handle);
      start = time() + latency_;
      if (start < pick.descent_start) {
        std::tie(item, belt) = itemAt(goal, start);
        PickPlan again = planner_.planPick(
          pick.motion.sample(start), start, item, belt, -0.5 * turn, lift, true);
        if (again.failure == Failure::None) {
          plan_place(again);
          send_checked(again.motion);
          pick = again;
        } else if (again.failure == Failure::NoSolution) {
          RCLCPP_WARN(get_logger(), "re-planning found no motion, keeping the first plan");
        } else {
          stopMotion();
          throw abortFor(again.failure, "pick");
        }
      }
    }
    waitUntil(pick.contact - vacuum_lead_, handle);
    setVacuum(true);
    waitUntil(pick.contact, handle);
    phase(Phase::PHASE_PICK);
    waitUntil(pick.leave - 0.003, handle);
    if (!held_) {
      waitUntil(pick.motion.end(), handle);
      throw Abort{Reason::VACUUM_NOT_HELD, "no part held at the pick"};
    }
    {
      const std::lock_guard lock(mutex_);
      payload_ = goal.payload;
    }
    carrying_ = true;
    send_checked(place.motion);
    phase(Phase::PHASE_TRANSFER);
    waitUntil(place.descent_start, handle);
    phase(Phase::PHASE_PLACE);
    waitUntil(place.contact, handle);
    carrying_ = false;
    if (dropped_) {
      waitUntil(place.motion.end(), handle);
      throw Abort{Reason::ITEM_DROPPED, "part lost before the place"};
    }
    setVacuum(false);
    waitUntil(place.leave, handle);
    phase(Phase::PHASE_RETREAT);
    // The retreat is under way; the next goal may continue from it.
    return place.motion.end();
  }

  std::string geometry_file_;
  Kinematics kin_;
  Limits limits_;
  Settings set_;
  Planner planner_;
  std::string base_frame_;
  double latency_;
  double vacuum_lead_;
  double max_error_;
  double encoder_age_;
  Eigen::Vector2d belt_direction_;

  std::mutex mutex_;  // guards the next block
  Belt belt_;
  std::optional<Motion> motion_;
  std::optional<Eigen::Vector4d> measured_;
  double tracking_error_{0.0};
  double payload_{0.0};

  std::atomic<bool> held_{false};
  std::atomic<bool> carrying_{false};
  std::atomic<bool> dropped_{false};
  std::atomic<bool> safety_stop_{false};
  std::atomic<bool> busy_{false};
  std::thread worker_;

  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr trajectory_;
  rclcpp::Publisher<Bool>::SharedPtr vacuum_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_;
  rclcpp::Subscription<robot_interfaces::msg::ConveyorState>::SharedPtr encoder_;
  rclcpp::Subscription<Bool>::SharedPtr held_sub_;
  rclcpp::Subscription<Bool>::SharedPtr safety_;
  rclcpp_action::Server<PickPlace>::SharedPtr server_;
};

}  // namespace delta_motion

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const auto node = std::make_shared<delta_motion::MotionNode>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
