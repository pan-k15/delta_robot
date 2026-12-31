#include <gtest/gtest.h>

#include <map>

#include "item_stream.hpp"

StreamSettings settings(uint32_t seed)
{
  StreamSettings s;
  s.seed = seed;
  s.rate = 2.0;
  s.rate_jitter = 0.4;
  s.max_y = 0.09;
  s.max_yaw = 3.14;
  s.classes = {
    {"a", false, {}, 3.0, {0.02, 0.08}, {0.02, 0.08}, {0.02, 0.5}},
    {"b", true, {}, 1.0, {0.03, 0.04}, {0.02, 0.03}, {0.1, 0.2}}};
  return s;
}

TEST(ItemStream, SameSeedSameItems)
{
  ItemStream a(settings(7)), b(settings(7)), c(settings(8));
  int different = 0;
  for (int i = 0; i < 500; ++i) {
    const Item x = a.next(), y = b.next(), z = c.next();
    ASSERT_EQ(x.type, y.type);
    ASSERT_EQ(x.x, y.x);
    ASSERT_EQ(x.mass, y.mass);
    ASSERT_EQ(x.lateral, y.lateral);
    ASSERT_EQ(x.interval, y.interval);
    different += x.x != z.x;
  }
  EXPECT_GT(different, 490);
}

TEST(ItemStream, KeepsRangesMixAndRate)
{
  ItemStream stream(settings(1));
  std::map<std::size_t, int> count;
  double time = 0.0;
  for (int i = 0; i < 4000; ++i) {
    const Item x = stream.next();
    ++count[x.type];
    time += x.interval;
    ASSERT_GE(x.x, x.type ? 0.03 : 0.02);
    ASSERT_LE(x.x, x.type ? 0.04 : 0.08);
    ASSERT_LE(std::abs(x.lateral), 0.09);
    if (x.type) {ASSERT_EQ(x.x, x.y);}
  }
  EXPECT_NEAR(count[0] / 4000.0, 0.75, 0.03);
  EXPECT_NEAR(4000.0 / time, 2.0, 0.05);
}
