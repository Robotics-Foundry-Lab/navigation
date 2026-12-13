// Nav2 costmap layer that clears ghost obstacles with the VL53L5CX 8x8 ToF imager.
//
// The layer keeps no costmap of its own. For every cell in front of the robot it checks the latest
// ToF frame and writes FREE_SPACE into the master grid only if every point of the cell's column
// between min_height and max_height (robot base frame) lies inside a ToF zone that measured a range
// beyond that point plus range_margin. A zone reports its closest target, so a valid range means
// the whole zone cone up to that range is empty. Zones without a return (NaN), too-close junk
// readings, and space outside the field of view count as unknown and block clearing.
//
// With clear_footprint it also writes FREE_SPACE into the robot's footprint: the robot is there,
// so nothing else can be. nvblox and the static map have no footprint clearing of their own, and
// a ghost under the robot (where no sensor looks) makes every motion and recovery "collide".
// With clear_lidar it frees cells near the robot (within lidar_clear_radius, outside the front
// sector of +-lidar_front_exclusion_deg) that the lidar beams passed beyond. The lidar only sees
// its 15 cm plane, so this removes low objects there that only the camera/nvblox saw: accepted
// beside and behind the robot (no camera looks there again, so their marks never get cleared and
// block turning in place), not in front, where camera, nvblox and ToF still guard low objects.
// With mark_tof it also marks what the ToF sees: zone returns between mark_min_height and
// mark_max_height (base frame) within mark_max_dist of base_link become LETHAL once a cell was hit
// in mark_min_hits frames, and stay for mark_persistence s after the last hit (or until a ToF frame
// verifies the cell free). The camera sees the floor only from ~0.58 m and camera_layer's 2D
// raytracing clears low objects under rays to farther points, so without this a shoe right in
// front vanished from the costmap and the robot drove onto it (run 0012).
// clear_tof: false gives a footprint-only instance (no ToF subscription), e.g. for the global
// costmap.
//
// Put it after the layers whose ghosts it should remove (nvblox_layer, camera_layer) and before
// the layers it must never clear (lidar obstacle_layer) and the inflation layer.

#ifndef TOF_CLEARING_LAYER__TOF_CLEARING_LAYER_HPP_
#define TOF_CLEARING_LAYER__TOF_CLEARING_LAYER_HPP_

#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "nav2_costmap_2d/layer.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2/LinearMath/Transform.h"

namespace tof_clearing_layer
{

class ToFClearingLayer : public nav2_costmap_2d::Layer
{
public:
  ToFClearingLayer() = default;

  void onInitialize() override;
  void activate() override;
  void deactivate() override;
  void reset() override;
  bool isClearable() override {return false;}

  void updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double * min_x, double * min_y, double * max_x, double * max_y) override;
  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid,
    int min_i, int min_j, int max_i, int max_j) override;

private:
  // One ToF frame: distance the sensor reported per zone (m), NaN = no valid target
  struct Frame
  {
    rclcpp::Time stamp;
    std::string frame_id;
    int rows{0};
    int cols{0};
    std::vector<float> range;
    std::vector<tf2::Vector3> hits;  // valid zone points (ToF frame), for marking
  };

  // A cell the ToF saw an obstacle in (global frame)
  struct Mark
  {
    double wx{0.0};
    double wy{0.0};
    int hits{0};
    rclcpp::Time last_hit;
  };

  using Cells = std::vector<std::pair<double, double>>;

  void cloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  void scanCallback(sensor_msgs::msg::LaserScan::ConstSharedPtr msg);
  // Frees the cells the latest ToF frame verifies (the ToF part of updateCosts)
  void clearByToF(
    nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j, int max_i, int max_j,
    Cells & cleared);
  // Frees cells near the robot that the latest scan saw through (the lidar part of updateCosts)
  void clearByLidar(
    nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j, int max_i, int max_j,
    Cells & cleared);
  // Records the latest frame's low hits and writes LETHAL for confirmed, recent marks
  void markByToF(nav2_costmap_2d::Costmap2D & master_grid, const Cells & verified_free);
  // True if the point q (ToF frame) lies in a zone that measured free space beyond it
  bool pointFree(const tf2::Vector3 & q, const Frame & frame) const;
  using CloudPub = rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>;
  void publishCleared(const std::shared_ptr<CloudPub> & pub, const Cells & cells);
  std::pair<long, long> cellKey(double wx, double wy) const;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  std::shared_ptr<CloudPub> cleared_pub_;
  std::shared_ptr<CloudPub> lidar_cleared_pub_;
  std::shared_ptr<CloudPub> marked_pub_;

  std::mutex mutex_;
  std::shared_ptr<const Frame> frame_;
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan_;

  std::string global_frame_;
  std::string robot_base_frame_;

  // ToF marks by global cell, and the stamp of the last frame they were updated from
  std::map<std::pair<long, long>, Mark> marks_;
  rclcpp::Time last_marked_stamp_{0, 0, RCL_ROS_TIME};

  // Footprint in the costmap's global frame, from the robot pose of the last updateBounds
  std::vector<geometry_msgs::msg::Point> transformed_footprint_;

  // Parameters
  bool clear_tof_{true};
  bool clear_footprint_{false};
  bool clear_lidar_{false};
  std::string scan_topic_;
  double lidar_clear_radius_{0.35};
  double lidar_front_exclusion_deg_{30.0};
  double lidar_range_margin_{0.05};
  double lidar_max_age_{0.5};
  std::string topic_;
  double min_height_{0.03};
  double max_height_{0.12};
  double height_step_{0.01};
  double range_margin_{0.05};
  double max_range_{1.0};
  double min_valid_range_{0.03};
  double no_return_free_range_{0.0};
  double max_frame_age_{0.3};
  double tf_timeout_{0.05};
  double fov_rad_{0.0};
  bool publish_cleared_{true};
  bool mark_tof_{false};
  double mark_min_height_{0.035};
  double mark_max_height_{0.25};
  double mark_max_dist_{0.40};
  int mark_min_hits_{2};
  double mark_persistence_{2.0};

  // Area whose costs this layer may change: last cycle's and this cycle's square around the robot
  double last_min_x_{0.0}, last_min_y_{0.0}, last_max_x_{0.0}, last_max_y_{0.0};
  bool has_last_bounds_{false};
};

}  // namespace tof_clearing_layer

#endif  // TOF_CLEARING_LAYER__TOF_CLEARING_LAYER_HPP_
