// Puts items on the belt, knows where every item really is, and removes the ones that are finished.
//
// Publishes the true item poses on cell/items. Writes one CSV line per item with its properties and
// where it ended up. This is the referee: the picking software does not see it.
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/entity.pb.h>
#include <gz/msgs/entity_factory.pb.h>
#include <gz/msgs/pose_v.pb.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>
#include <gz/transport/Node.hh>
#include <iomanip>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include "item_stream.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_interfaces/msg/conveyor_state.hpp"
#include "robot_interfaces/msg/detected_item_array.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "yaml-cpp/yaml.h"

using robot_interfaces::msg::DetectedItemArray;
using std_srvs::srv::SetBool;

class ItemSpawner : public rclcpp::Node
{
public:
  ItemSpawner()
  : Node("item_spawner"),
    cell_(YAML::LoadFile(declare_parameter<std::string>("cell_file"))),
    belt_top_(YAML::LoadFile(declare_parameter<std::string>("geometry_file"))["conveyor"]
      ["belt_top"].as<double>()),
    start_x_(declare_parameter<double>("start_x", -1.2)),
    min_gap_(declare_parameter<double>("min_gap", 0.03)),
    limit_(declare_parameter<int>("count", 0)),
    running_(declare_parameter<bool>("autostart", false)),
    settle_time_(declare_parameter<double>("settle_time", 1.0)),
    stream_(settings()),
    next_(stream_.next())
  {
    const auto log = declare_parameter<std::string>("log_file", "");
    if (!log.empty()) {
      const std::filesystem::path path(log);
      if (path.has_parent_path()) {std::filesystem::create_directories(path.parent_path());}
      log_.open(path);
      log_ << "item,class,size_x,size_y,size_z,mass,lateral,yaw,seed,belt_offset,spawned_at,ended_at,ended_in\n";
    }
    truth_ = create_publisher<DetectedItemArray>("cell/items", 10);
    encoder_ = create_subscription<robot_interfaces::msg::ConveyorState>(
      "conveyor/state", rclcpp::SensorDataQoS(),
      [this](const robot_interfaces::msg::ConveyorState & m) {onBelt(m);});
    run_ = create_service<SetBool>(
      "cell/run_items",
      [this](const SetBool::Request::SharedPtr q, SetBool::Response::SharedPtr r) {
        running_ = q->data;
        r->success = true;
      });
    tray_ = create_service<SetBool>(
      "cell/tray",
      [this](const SetBool::Request::SharedPtr q, SetBool::Response::SharedPtr r) {
        const std::lock_guard lock(mutex_);
        for (auto it = live_.begin(); it != live_.end(); ) {
          it = place(it->second.position) == "tray" ? finish(it, "tray") : std::next(it);
        }
        if (tray_present_ && !q->data) {remove("tray");}
        if (!tray_present_ && q->data) {create(traySdf(), "tray");}
        tray_present_ = q->data;
        r->success = true;
      });
    gz_.Subscribe("/world/delta_cell/dynamic_pose/info", &ItemSpawner::onPoses, this);
  }

private:
  struct Live
  {
    Item item;
    double spawned{};
    double belt_offset{};  // x minus belt travel, the same for the item's whole way on the belt
    double still_since{};
    gz::math::Vector3d position;
    gz::math::Quaterniond rotation;
    bool seen{false};
  };
  using Items = std::map<std::string, Live>;

  StreamSettings settings()
  {
    StreamSettings s;
    s.seed = static_cast<uint32_t>(declare_parameter<int>("seed", 1));
    s.rate = declare_parameter<double>("rate", 1.0);
    s.rate_jitter = declare_parameter<double>("rate_jitter", 0.0);
    s.max_y = declare_parameter<double>("max_y", 0.09);
    s.max_yaw = declare_parameter<double>("max_yaw", 3.14);
    const auto pair = [this](const std::string & key) {
        const auto v = declare_parameter<std::vector<double>>(key);
        if (v.size() != 2 || v[0] <= 0.0 || v[1] < v[0]) {
          throw std::runtime_error(key + " must be [low, high]");
        }
        return std::array<double, 2>{v[0], v[1]};
      };
    for (const auto & name : declare_parameter<std::vector<std::string>>("classes")) {
      ItemClass c;
      c.name = name;
      c.cylinder = declare_parameter<std::string>(name + ".shape") == "cylinder";
      const auto rgb = declare_parameter<std::vector<double>>(name + ".color");
      std::copy_n(rgb.begin(), 3, c.color.begin());
      c.weight = declare_parameter<double>(name + ".weight", 1.0);
      c.size = pair(name + ".size");
      c.height = pair(name + ".height");
      c.mass = pair(name + ".mass");
      s.classes.push_back(c);
    }
    settings_ = s;
    return s;
  }

  void onBelt(const robot_interfaces::msg::ConveyorState & belt)
  {
    const std::lock_guard lock(mutex_);
    const double now = rclcpp::Time(belt.header.stamp).seconds();
    if (!running_ || (limit_ > 0 && next_.number > limit_)) {
      last_time_ = now;
      return;
    }
    const double gap = 0.5 * (last_length_ + next_.length()) + min_gap_;
    if (now - last_time_ < next_.interval || (any_ && belt.position - last_travel_ < gap) ||
      belt.speed < 0.01)
    {
      return;
    }
    std::ostringstream name;
    name << "item_" << std::setw(5) << std::setfill('0') << next_.number;
    create(itemSdf(next_, name.str(), belt.speed), name.str());
    Live live;
    live.item = next_;
    live.spawned = now;
    live.belt_offset = start_x_ - belt.position;
    live_[name.str()] = live;
    last_time_ = now;
    last_travel_ = belt.position;
    last_length_ = next_.length();
    any_ = true;
    next_ = stream_.next();
  }

  std::string itemSdf(const Item & i, const std::string & name, double speed) const
  {
    const auto & c = settings_.classes[i.type];
    std::ostringstream shape, s;
    double ixx, iyy, izz;
    if (c.cylinder) {
      shape << "<cylinder><radius>" << i.x / 2 << "</radius><length>" << i.z << "</length></cylinder>";
      ixx = iyy = i.mass * (3 * i.x * i.x / 4 + i.z * i.z) / 12;
      izz = i.mass * i.x * i.x / 8;
    } else {
      shape << "<box><size>" << i.x << " " << i.y << " " << i.z << "</size></box>";
      ixx = i.mass * (i.y * i.y + i.z * i.z) / 12;
      iyy = i.mass * (i.x * i.x + i.z * i.z) / 12;
      izz = i.mass * (i.x * i.x + i.y * i.y) / 12;
    }
    const std::string rgb = std::to_string(c.color[0]) + " " + std::to_string(c.color[1]) + " " +
      std::to_string(c.color[2]) + " 1";
    s << "<sdf version='1.11'><model name='" << name << "'><pose>" << start_x_ << " " << i.lateral
      << " " << belt_top_ + i.z / 2 + 0.0005 << " 0 0 " << i.yaw << "</pose><link name='link'>"
      << "<inertial><mass>" << i.mass << "</mass><inertia><ixx>" << ixx << "</ixx><iyy>" << iyy
      << "</iyy><izz>" << izz << "</izz></inertia></inertial>"
      << "<collision name='hull'><geometry>" << shape.str() << "</geometry><surface><friction><ode>"
      << "<mu>0.6</mu><mu2>0.6</mu2></ode></friction></surface></collision>"
      << "<visual name='body'><geometry>" << shape.str() << "</geometry><material><ambient>" << rgb
      << "</ambient><diffuse>" << rgb << "</diffuse></material></visual></link>"
      << "<plugin filename='start_moving' name='robot_simulation::StartMoving'><velocity>" << speed
      << " 0 0</velocity></plugin></model></sdf>";
    return s.str();
  }

  std::string traySdf() const
  {
    const auto t = cell_["tray"];
    const auto c = cell_["bins"]["centers"][t["bin"].as<std::string>()];
    const double x = t["size"][0].as<double>(), y = t["size"][1].as<double>();
    std::ostringstream s;
    s << "<sdf version='1.11'><model name='tray'><static>true</static><pose>" << c[0].as<double>()
      << " " << c[1].as<double>() << " " << t["floor"].as<double>() << " 0 0 0</pose><link name='l'>";
    const auto part = [&s](const char * name, double px, double py, double pz, double sx, double sy,
        double sz) {
        for (const char * kind : {"visual", "collision"}) {
          s << "<" << kind << " name='" << name << kind[0] << "'><pose>" << px << " " << py << " " << pz
            << " 0 0 0</pose><geometry><box><size>" << sx << " " << sy << " " << sz
            << "</size></box></geometry>";
          if (*kind == 'v') {
            s << "<material><ambient>0.8 0.8 0.75 1</ambient><diffuse>0.8 0.8 0.75 1</diffuse>"
              << "</material>";
          }
          s << "</" << kind << ">";
        }
      };
    part("floor", 0, 0, -0.002, x, y, 0.004);
    s << "</link></model></sdf>";
    return s.str();
  }

  void create(const std::string & sdf, const std::string & name)
  {
    gz::msgs::EntityFactory request;
    request.set_sdf(sdf);
    request.set_name(name);
    gz_.Request("/world/delta_cell/create", request, &ItemSpawner::onReply, this);
  }

  void remove(const std::string & name)
  {
    gz::msgs::Entity request;
    request.set_name(name);
    request.set_type(gz::msgs::Entity::MODEL);
    gz_.Request("/world/delta_cell/remove", request, &ItemSpawner::onReply, this);
  }

  void onReply(const gz::msgs::Boolean &, const bool ok)
  {
    if (!ok) {RCLCPP_ERROR(get_logger(), "Gazebo refused to create or remove an item");}
  }

  /// Which container a point is in.
  std::string place(const gz::math::Vector3d & p) const
  {
    const auto bins = cell_["bins"];
    const double sx = bins["size"][0].as<double>() / 2, sy = bins["size"][1].as<double>() / 2;
    for (const auto & bin : bins["centers"]) {
      if (std::abs(p.X() - bin.second[0].as<double>()) > sx + 0.013 ||
        std::abs(p.Y() - bin.second[1].as<double>()) > sy + 0.005) {continue;}
      if (tray_present_ && bin.first.as<std::string>() == cell_["tray"]["bin"].as<std::string>()) {
        if (p.Z() > cell_["tray"]["floor"].as<double>()) {return "tray";}
      }
      if (p.Z() < bins["rim"].as<double>()) {return bin.first.as<std::string>();}
    }
    return "";
  }

  Items::iterator finish(Items::iterator it, const std::string & where)
  {
    const auto & live = it->second;
    if (log_.is_open()) {
      const auto & i = live.item;
      log_ << std::setprecision(9) << it->first << ',' << settings_.classes[i.type].name << ','
           << i.x << ',' << i.y << ',' << i.z << ',' << i.mass << ',' << i.lateral << ',' << i.yaw
           << ',' << settings_.seed << ',' << live.belt_offset << ',' << live.spawned << ',' << time_ << ',' << where
           << std::endl;
    }
    remove(it->first);
    return live_.erase(it);
  }

  void onPoses(const gz::msgs::Pose_V & msg)
  {
    const std::lock_guard lock(mutex_);
    time_ = msg.header().stamp().sec() + msg.header().stamp().nsec() * 1e-9;
    DetectedItemArray out;
    out.header.stamp.sec = static_cast<int32_t>(msg.header().stamp().sec());
    out.header.stamp.nanosec = static_cast<uint32_t>(msg.header().stamp().nsec());
    out.header.frame_id = "base_link";
    for (const auto & pose : msg.pose()) {
      const auto it = live_.find(pose.name());
      if (it == live_.end()) {continue;}
      auto & live = it->second;
      const gz::math::Vector3d p(pose.position().x(), pose.position().y(), pose.position().z());
      if (!live.seen || (p - live.position).Length() > 2e-4) {live.still_since = time_;}
      live.position = p;
      live.rotation = {pose.orientation().w(), pose.orientation().x(), pose.orientation().y(),
        pose.orientation().z()};
      live.seen = true;
    }
    for (auto it = live_.begin(); it != live_.end(); ) {
      const auto & live = it->second;
      if (!live.seen) {++it; continue;}
      const std::string where = place(live.position);
      if (live.position.X() > cell_["belt"]["end"].as<double>() - 0.05) {
        it = finish(it, "belt_end");
        continue;
      }
      const bool settled = time_ - live.still_since > settle_time_;
      if (settled && !where.empty() && where != "tray") {
        it = finish(it, where);  // the bin is emptied, so that it never fills up
        continue;
      }
      if (live.position.Z() < belt_top_ - 0.3) {
        it = finish(it, "floor");
        continue;
      }
      robot_interfaces::msg::DetectedItem item;
      item.header = out.header;
      item.item_id = it->first;
      item.item_class = settings_.classes[live.item.type].name;
      // Centre of the top face.
      const auto top = live.position + live.rotation.RotateVector({0, 0, live.item.z / 2});
      item.pose.position.x = top.X();
      item.pose.position.y = top.Y();
      item.pose.position.z = top.Z();
      item.pose.orientation.w = live.rotation.W();
      item.pose.orientation.x = live.rotation.X();
      item.pose.orientation.y = live.rotation.Y();
      item.pose.orientation.z = live.rotation.Z();
      item.size.x = live.item.x;
      item.size.y = live.item.y;
      item.size.z = live.item.z;
      out.items.push_back(item);
      ++it;
    }
    truth_->publish(out);
  }

  YAML::Node cell_;
  double belt_top_, start_x_, min_gap_;
  int64_t limit_;
  bool running_;
  double settle_time_;
  StreamSettings settings_;
  ItemStream stream_;
  Item next_;
  std::ofstream log_;
  std::mutex mutex_;
  Items live_;
  double time_{0.0}, last_time_{0.0}, last_travel_{0.0}, last_length_{0.0};
  bool any_{false};
  bool tray_present_{false};
  rclcpp::Publisher<DetectedItemArray>::SharedPtr truth_;
  rclcpp::Subscription<robot_interfaces::msg::ConveyorState>::SharedPtr encoder_;
  rclcpp::Service<SetBool>::SharedPtr run_, tray_;
  gz::transport::Node gz_;  // last: its callbacks use everything above
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ItemSpawner>());
  rclcpp::shutdown();
  return 0;
}
