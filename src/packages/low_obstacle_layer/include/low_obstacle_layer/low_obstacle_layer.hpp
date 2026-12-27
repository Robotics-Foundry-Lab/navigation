// Nav2 costmap layer for obstacles below the lidar, from the small depth images of depth_reducer.
//
// Unlike an ObstacleLayer it remembers what it saw: the camera sees the floor only from ~0.58 m, so
// everything that the robot drives around closely is out of its view. ObstacleLayer clears along the rays
// in 2D and forgets a chair base as soon as a ray passes above it. Here a mark goes only if
//   - the camera sees through its whole cell in min_free images in a row,
//   - or the robot has driven max_travel since it was last seen (or max_age is over),
//   - or the robot stands on it, or it is farther away than keep_radius,
//   - or Nav2 has cleared the costmap again and again for stuck_time, or the map was restarted.
// What reaches up to the lidar goes after a shorter way (max_travel_tall): the lidar sees people come and
// go. But it cannot replace the marks: it looks through the openings of a pallet.
//
// Put it after layers that clear cells the lidar looked over (tof_clearing_layer with clear_lidar), and
// before the inflation layer.

#ifndef LOW_OBSTACLE_LAYER__LOW_OBSTACLE_LAYER_HPP_
#define LOW_OBSTACLE_LAYER__LOW_OBSTACLE_LAYER_HPP_

#include <atomic>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "low_obstacle_layer/low_obstacles.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace low_obstacle_layer
{

class LowObstacleLayer : public nav2_costmap_2d::Layer
{
public:
  void onInitialize() override;
  void activate() override;
  void deactivate() override;
  void reset() override;
  bool isClearable() override {return true;}

  void updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double * min_x, double * min_y, double * max_x, double * max_y) override;
  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid,
    int min_i, int min_j, int max_i, int max_j) override;

private:
  void takeImages();
  void publishMarks();

  std::mutex mutex_;              // images_ and info_
  std::deque<sensor_msgs::msg::Image::ConstSharedPtr> images_;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr info_;
  rclcpp::Time last_image_{0, 0, RCL_ROS_TIME};

  std::atomic<bool> cleared_{false};
  LowObstacles obstacles_;
  bool free_footprint_{false};
  std::vector<std::pair<double, double>> outline_;     // of the robot
  double resolution_{0.05};       // of the marks
  std::vector<std::pair<double, double>> cells_;    // marked in this cycle
  std::vector<std::pair<double, double>> before_;   // and in the one before
  std::string global_frame_;

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
};

}  // namespace low_obstacle_layer

#endif  // LOW_OBSTACLE_LAYER__LOW_OBSTACLE_LAYER_HPP_
