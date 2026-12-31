// Publishes the effector transform and the forearm markers from the three arm joint angles.
#include <tf2_ros/transform_broadcaster.h>

#include <algorithm>
#include <memory>
#include <optional>
#include <string>

#include "delta_motion/kinematics.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "visualization_msgs/msg/marker.hpp"

class DeltaTf : public rclcpp::Node
{
public:
  DeltaTf()
  : Node("delta_tf"),
    kinematics_(delta_motion::loadGeometry(declare_parameter<std::string>("geometry_file"))),
    base_frame_(declare_parameter<std::string>("base_frame", "base_link")),
    effector_frame_(declare_parameter<std::string>("effector_frame", "effector")),
    rod_diameter_(declare_parameter<double>("rod_diameter", 0.012)),
    broadcaster_(*this)
  {
    markers_ = create_publisher<visualization_msgs::msg::Marker>("forearms", 10);
    joints_ = create_subscription<sensor_msgs::msg::JointState>(
      "joint_states", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::JointState & msg) {onJoints(msg);});
  }

private:
  std::optional<delta_motion::Angles> armAngles(const sensor_msgs::msg::JointState & msg) const
  {
    delta_motion::Angles out;
    for (std::size_t i = 0; i < 3; ++i) {
      const auto & name = kinematics_.geometry().arm_names[i];
      const auto it = std::find(msg.name.begin(), msg.name.end(), name);
      const auto n = static_cast<std::size_t>(it - msg.name.begin());
      if (it == msg.name.end() || n >= msg.position.size()) {
        return std::nullopt;  // a message about other joints
      }
      out[static_cast<Eigen::Index>(i)] = msg.position[n];
    }
    return out;
  }

  void onJoints(const sensor_msgs::msg::JointState & msg)
  {
    const auto arms = armAngles(msg);
    if (!arms) {
      return;
    }
    const auto tip = kinematics_.forward(*arms);
    if (!tip) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "no effector position for these arm angles");
      return;
    }
    const auto & g = kinematics_.geometry();
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = msg.header.stamp;
    tf.header.frame_id = base_frame_;
    tf.child_frame_id = effector_frame_;
    tf.transform.translation.x = tip->x();
    tf.transform.translation.y = tip->y();
    tf.transform.translation.z = tip->z() + g.tool_length;
    broadcaster_.sendTransform(tf);

    visualization_msgs::msg::Marker rods;
    rods.header = tf.header;
    rods.ns = "forearms";
    rods.type = visualization_msgs::msg::Marker::LINE_LIST;
    rods.scale.x = rod_diameter_;
    rods.color.r = rods.color.g = rods.color.b = 0.1F;
    rods.color.a = 1.0F;
    rods.pose.orientation.w = 1.0;
    for (std::size_t i = 0; i < 3; ++i) {
      for (const double side : {0.5, -0.5}) {
        const Eigen::Vector3d offset = kinematics_.tangent(i) * side * g.rod_spacing;
        for (const Eigen::Vector3d & p : {
            Eigen::Vector3d(kinematics_.elbow(i, (*arms)[static_cast<Eigen::Index>(i)]) + offset),
            Eigen::Vector3d(kinematics_.effectorJoint(i, *tip) + offset)})
        {
          geometry_msgs::msg::Point point;
          point.x = p.x();
          point.y = p.y();
          point.z = p.z();
          rods.points.push_back(point);
        }
      }
    }
    markers_->publish(rods);
  }

  delta_motion::Kinematics kinematics_;
  std::string base_frame_;
  std::string effector_frame_;
  double rod_diameter_;
  tf2_ros::TransformBroadcaster broadcaster_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr markers_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DeltaTf>());
  rclcpp::shutdown();
  return 0;
}
