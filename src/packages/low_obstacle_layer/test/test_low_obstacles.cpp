// A camera 20 cm above the floor that looks 20 deg down, at boxes on the floor.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "low_obstacle_layer/low_obstacles.hpp"

using low_obstacle_layer::DepthView;
using low_obstacle_layer::LowObstacles;
using low_obstacle_layer::reduceDepth;

struct Box
{
  double x0, x1, y0, y1, height;
};

// Depth image from (x, 0): rays against the floor, the boxes and a wall 4 m ahead
DepthView look(double x, double stamp, const std::vector<Box> & boxes)
{
  DepthView v;
  v.width = 160;
  v.height = 120;
  v.fx = v.fy = 96.0;
  v.cx = 79.5;
  v.cy = 59.5;
  v.stamp = stamp;
  const double a = 20.0 * M_PI / 180.0, c = std::cos(a), s = std::sin(a);
  // columns: right, down, forward of the camera in the global frame
  v.global_from_camera = tf2::Transform(
    tf2::Matrix3x3(0, -s, c, -1, 0, 0, 0, -c, -s), tf2::Vector3(x, 0, 0.2));
  const tf2::Vector3 o = v.global_from_camera.getOrigin();
  for (int j = 0; j < v.height; ++j) {
    for (int i = 0; i < v.width; ++i) {
      const tf2::Vector3 d = v.global_from_camera.getBasis() *
        tf2::Vector3((i - v.cx) / v.fx, (j - v.cy) / v.fy, 1.0);
      double t = (x + 4.0 - o.x()) / d.x();
      if (d.z() < 0) {
        t = std::min(t, -o.z() / d.z());
      }
      for (const auto & b : boxes) {
        double in = 0.0, out = 1e9;
        const double lo[3] = {b.x0, b.y0, 0.0}, hi[3] = {b.x1, b.y1, b.height};
        for (int k = 0; k < 3; ++k) {
          const double p = (lo[k] - o[k]) / d[k], q = (hi[k] - o[k]) / d[k];
          in = std::max(in, std::min(p, q));
          out = std::min(out, std::max(p, q));
        }
        if (in < out && in > 0.0) {
          t = std::min(t, in);
        }
      }
      v.mm.push_back(static_cast<uint16_t>(std::lround(1000 * t)));
    }
  }
  return v;
}

bool marked(const LowObstacles & o, double x, double y)
{
  for (const auto & c : o.cells()) {
    if (std::hypot(c.first - x, c.second - y) < 0.06) {
      return true;
    }
  }
  return false;
}

const Box kRail{1.0, 1.04, -0.15, 0.15, 0.06};     // like an arm of a chair base

TEST(LowObstacles, NewCameraTiltDropsTheMarks)
{
  LowObstacles o;
  const DepthView right = look(0.0, 0.0, {});
  DepthView wrong = right;                          // 4 deg too far up: the floor seems to rise
  tf2::Matrix3x3 up;
  up.setRPY(0.0, -4.0 * M_PI / 180.0, 0.0);
  wrong.global_from_camera.setBasis(up * right.global_from_camera.getBasis());
  for (int i = 0; i < 3; ++i) {
    o.add(wrong);
  }
  EXPECT_FALSE(o.cells().empty());
  o.add(right);
  EXPECT_TRUE(o.marks().empty());
}

TEST(LowObstacles, TurningKeepsTheMarks)
{
  LowObstacles o;
  DepthView v = look(0.0, 0.0, {kRail});
  for (int i = 0; i < 3; ++i) {
    o.add(v);
  }
  const size_t before = o.marks().size();
  EXPECT_GT(before, 0u);
  tf2::Matrix3x3 turn;
  turn.setRPY(0.0, 0.0, M_PI);
  v.global_from_camera.setBasis(turn * v.global_from_camera.getBasis());
  v.mm.assign(v.mm.size(), 0);                      // sees nothing there
  o.add(v);
  EXPECT_EQ(o.marks().size(), before);
}

TEST(LowObstacles, EmptyFloorHasNoMarks)
{
  LowObstacles o;
  for (int i = 0; i < 5; ++i) {
    o.add(look(0.0, i * 0.1, {}));
  }
  EXPECT_TRUE(o.marks().empty());
}

TEST(LowObstacles, MarksALowRailAfterThreeImages)
{
  LowObstacles o;
  o.add(look(0.0, 0.0, {kRail}));
  o.add(look(0.0, 0.1, {kRail}));
  EXPECT_TRUE(o.cells().empty());
  o.add(look(0.0, 0.2, {kRail}));
  EXPECT_TRUE(marked(o, 1.02, 0.0));
  EXPECT_TRUE(marked(o, 1.02, 0.12));
}

TEST(LowObstacles, RemembersWhatIsTooCloseForTheCamera)
{
  LowObstacles o;
  double t = 0.0;
  for (double x = 0.0; x < 0.8; x += 0.05) {       // up to 20 cm in front of it
    o.add(look(x, t += 0.1, {kRail}));
  }
  for (int i = 0; i < 20; ++i) {
    o.add(look(0.8, t += 0.1, {kRail}));
  }
  EXPECT_TRUE(marked(o, 1.02, 0.0));
}

TEST(LowObstacles, ForgetsWhatWasTakenAway)
{
  LowObstacles o;
  for (int i = 0; i < 5; ++i) {
    o.add(look(0.0, i * 0.1, {kRail}));
  }
  for (int i = 5; i < 9; ++i) {
    o.add(look(0.0, i * 0.1, {}));
  }
  EXPECT_FALSE(marked(o, 1.02, 0.0));
}

TEST(LowObstacles, ForgetsTallThingsSooner)
{
  for (const double height : {0.12, 0.5}) {
    LowObstacles o;
    for (int i = 0; i < 5; ++i) {
      o.add(look(0.0, i * 0.1, {{1.0, 1.2, -0.2, 0.2, height}}));
    }
    EXPECT_TRUE(marked(o, 1.0, 0.0));
    for (int i = 0; i < 5; ++i) {                    // 2 m
      o.forget(1.0, i % 2 ? 0.5 : 0.0, 0.0, 0.0, {});
    }
    EXPECT_EQ(marked(o, 1.0, 0.0), height < 0.16);
  }
}

TEST(LowObstacles, ForgetsOldFarAndUnderTheRobot)
{
  LowObstacles o;
  const auto see = [&]() {
      for (int i = 0; i < 3; ++i) {
        o.add(look(0.0, i * 0.1, {kRail}));
      }
      ASSERT_TRUE(marked(o, 1.02, 0.0));
    };
  const std::vector<std::pair<double, double>> away{{-.1, -.1}, {.1, -.1}, {.1, .1}, {-.1, .1}};
  see();
  o.forget(200.0, 0.0, 0.0, 0.0, away);            // waits
  EXPECT_TRUE(marked(o, 1.02, 0.0));
  o.forget(301.0, 0.0, 0.0, 0.0, away);
  EXPECT_TRUE(o.marks().empty());
  see();
  for (int i = 0; i < 7; ++i) {                      // drives 3.5 m back and forth
    o.forget(1.0, i % 2 ? 0.5 : 0.0, 0.0, 0.0, away);
  }
  EXPECT_TRUE(marked(o, 1.02, 0.0));
  o.forget(1.0, 0.0, 0.0, 3.1, away);              // and turns around, 0.6 m
  o.forget(1.0, 0.5, 0.0, 3.1, away);
  EXPECT_TRUE(o.marks().empty());
  see();
  o.forget(1.0, 5.0, 0.0, 3.1, away);              // jumps: a new map
  EXPECT_TRUE(o.marks().empty());
  o.clear();
  see();
  o.forget(1.0, 1.0, 0.0, 3.1, {{.9, -.05}, {1.1, -.05}, {1.1, .05}, {.9, .05}});
  EXPECT_FALSE(marked(o, 1.02, 0.0));
  EXPECT_TRUE(marked(o, 1.02, 0.12));
}

TEST(LowObstacles, SurvivesClearingUnlessStuck)
{
  LowObstacles o;
  for (int i = 0; i < 3; ++i) {
    o.add(look(0.0, i * 0.1, {kRail}));
  }
  o.costmapCleared(1.0);
  o.costmapCleared(1.1);
  o.costmapCleared(25.0);                            // long after: something else
  EXPECT_TRUE(marked(o, 1.02, 0.0));
  for (double t = 26.0; t < 44.0; t += 5.0) {
    o.costmapCleared(t);
  }
  EXPECT_TRUE(marked(o, 1.02, 0.0));
  o.costmapCleared(46.0);
  EXPECT_TRUE(o.marks().empty());
}

TEST(ReduceDepth, KeepsThinThingsAndDropsSinglePixels)
{
  std::vector<uint16_t> image(8 * 4, 2000);
  image[1] = 500;                                              // one wrong pixel in the left block
  for (int v = 0; v < 4; ++v) {
    image[v * 8 + 6] = 1000;                                   // a line in the right block
  }
  const auto out = reduceDepth(reinterpret_cast<const uint8_t *>(image.data()), 8, 4, 16, 4);
  ASSERT_EQ(out.size(), 2u);
  EXPECT_EQ(out[0], 2000);
  EXPECT_EQ(out[1], 1000);
  image.assign(8 * 4, 0);
  image[0] = image[1] = image[2] = 700;                        // hardly anything measured
  EXPECT_EQ(reduceDepth(reinterpret_cast<const uint8_t *>(image.data()), 8, 4, 16, 4)[0], 0);
}
