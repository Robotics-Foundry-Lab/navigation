// What the layer and the reducer compute, without ROS, so that it can be tested alone.

#ifndef LOW_OBSTACLE_LAYER__LOW_OBSTACLES_HPP_
#define LOW_OBSTACLE_LAYER__LOW_OBSTACLES_HPP_

#include <cstddef>
#include <cstdint>
#include <map>
#include <utility>
#include <vector>

#include "tf2/LinearMath/Transform.h"

namespace low_obstacle_layer
{

// Shrinks a depth image (mm, 0 = nothing measured) by `factor` in both directions. Each new pixel is
// the third smallest distance of its block: thin things in front of the floor survive (the mean would
// blur them away), one or two wrong pixels do not. 0 if less than a quarter of the block was measured.
std::vector<uint16_t> reduceDepth(
  const uint8_t * data, int width, int height, size_t step, int factor);

struct DepthView
{
  std::vector<uint16_t> mm;       // reduced depth image
  int width{0}, height{0};
  double fx{0.0}, fy{0.0}, cx{0.0}, cy{0.0};   // of the reduced image
  tf2::Transform global_from_camera;           // optical frame: z forward, x right, y down
  double stamp{0.0};              // s
};

struct Settings
{
  double resolution{0.05};
  double min_height{0.03};        // global frame
  double max_height{0.20};
  double lidar_height{0.16};      // what reaches up to here is tall, see max_travel_tall
  double max_range{1.5};          // m on the floor, from the camera, for marking
  int min_points{2};              // pixels in a cell, in one image
  int min_hits{3};                // images until a mark counts
  int min_free{3};                // images in a row that see through a cell until its mark goes
  double free_margin{0.05};       // m, see-through means: measured at least this far behind the cell
  // Until a mark goes that was not hit again. The odometry drifts while driving, so an old mark gets
  // off its place; beside a waiting robot it has to stay. Turning by 1 rad counts like 0.2 m
  double max_travel{4.0};         // m
  double max_travel_tall{1.5};    // m, for tall things: mostly the lidar sees them, and sees them go away
  double max_age{300.0};          // s
  double keep_radius{3.0};        // m around the robot
  double stuck_time{20.0};        // s, see costmapCleared()
  double max_tilt_change{0.005};  // rad (0.3 deg), see add()
};

class LowObstacles
{
public:
  struct Mark
  {
    int hits{0};
    int tall{0};                  // images in which it reached lidar_height
    int free{0};
    double top{0.0};              // highest point seen below lidar_height
    double last_hit{0.0};         // s
    double travel{0.0};           // m, what the robot had driven then
  };
  using Cell = std::pair<long, long>;   // floor(x / resolution), floor(y / resolution)

  explicit LowObstacles(const Settings & settings = Settings())
  : settings_(settings) {}

  // Drops all marks when the camera tilt has changed: the transformations feature measures it anew a moment
  // after the camera starts, and what was marked with the wrong angle can be floor (run 0044)
  void add(const DepthView & view);
  // Forgets old marks, those far away and those inside of the footprint (convex, global frame)
  void forget(
    double now, double robot_x, double robot_y, double robot_yaw,
    const std::vector<std::pair<double, double>> & footprint);
  void clear() {marks_.clear(); has_pose_ = false;}
  // Nav2 clears the costmap each time it finds no way. Forgetting a chair base beside the robot then would
  // lead right into it, so the marks stay. Unless it goes on for stuck_time with less than 10 s in between:
  // then a wrong mark may be the reason
  void costmapCleared(double now);
  // Centers of the cells that count as low obstacles
  std::vector<std::pair<double, double>> cells() const;
  const std::map<Cell, Mark> & marks() const {return marks_;}

private:
  bool seenThrough(const Cell & cell, const Mark & mark, const DepthView & view) const;

  Settings settings_;
  std::map<Cell, Mark> marks_;
  bool has_pose_{false};
  double x_{0.0}, y_{0.0}, yaw_{0.0};   // of the robot, at the last forget()
  double travel_{0.0};
  bool has_tilt_{false};
  double tilt_{0.0};              // rad, of the camera in the latest image, up is positive
  double clears_begin_{0.0}, clears_last_{-1e9};
};

}  // namespace low_obstacle_layer

#endif  // LOW_OBSTACLE_LAYER__LOW_OBSTACLES_HPP_
