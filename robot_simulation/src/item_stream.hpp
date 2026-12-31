// The random but repeatable sequence of items. No ROS or Gazebo here.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <random>
#include <string>
#include <vector>

struct ItemClass
{
  std::string name;
  bool cylinder{false};
  std::array<double, 3> color{};
  double weight{1.0};
  std::array<double, 2> size{}, height{}, mass{};
};

struct StreamSettings
{
  uint32_t seed{1};
  double rate{1.0}, rate_jitter{0.0}, max_y{0.0}, max_yaw{0.0};
  std::vector<ItemClass> classes;
};

struct Item
{
  int number{0};
  std::size_t type{0};
  double x{}, y{}, z{};     // outer size
  double mass{}, lateral{}, yaw{};
  double interval{};        // s since the item before
  double length() const     // along the belt, for the gap
  {
    return std::abs(std::cos(yaw)) * x + std::abs(std::sin(yaw)) * y;
  }
};

class ItemStream
{
public:
  explicit ItemStream(StreamSettings settings)
  : set_(std::move(settings)), rng_(set_.seed) {}

  Item next()
  {
    Item item;
    item.number = ++count_;
    double total = 0.0;
    for (const auto & c : set_.classes) {total += c.weight;}
    double pick = uniform(0.0, total);
    while (item.type + 1 < set_.classes.size() && pick >= set_.classes[item.type].weight) {
      pick -= set_.classes[item.type++].weight;
    }
    const auto & c = set_.classes[item.type];
    item.x = uniform(c.size[0], c.size[1]);
    const double other = uniform(c.size[0], c.size[1]);
    item.y = c.cylinder ? item.x : other;
    item.z = uniform(c.height[0], c.height[1]);
    item.mass = uniform(c.mass[0], c.mass[1]);
    item.lateral = uniform(-set_.max_y, set_.max_y);
    item.yaw = uniform(-set_.max_yaw, set_.max_yaw);
    item.interval = uniform(1.0 - set_.rate_jitter, 1.0 + set_.rate_jitter) / set_.rate;
    return item;
  }

private:
  // Not std::uniform_real_distribution: its result differs between standard libraries.
  double uniform(double low, double high) {return low + (high - low) * (rng_() / 4294967296.0);}
  StreamSettings set_;
  std::mt19937 rng_;
  int count_{0};
};
