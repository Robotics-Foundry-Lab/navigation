#include "low_obstacle_layer/low_obstacle_layer.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <set>
#include <stdexcept>
#include <utility>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/footprint.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/exceptions.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace low_obstacle_layer
{

void LowObstacleLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error{"LowObstacleLayer: failed to lock node"};
  }
  const auto get = [&](const std::string & key, auto value) {
      declareParameter(key, rclcpp::ParameterValue(value));
      node->get_parameter(name_ + "." + key, value);
      return value;
    };
  enabled_ = get("enabled", true);
  free_footprint_ = get("free_footprint", false);
  const std::string topic = get("topic", std::string("/depth_reducer/depth"));
  const std::string info_topic = get("camera_info_topic", std::string("/camera0/depth/camera_info"));
  Settings s;
  s.resolution = resolution_ = layered_costmap_->getCostmap()->getResolution();
  s.min_height = get("min_height", s.min_height);
  s.max_height = get("max_height", s.max_height);
  s.lidar_height = get("lidar_height", s.lidar_height);
  s.max_range = get("max_range", s.max_range);
  s.min_points = get("min_points", s.min_points);
  s.min_hits = get("min_hits", s.min_hits);
  s.min_free = get("min_free", s.min_free);
  s.free_margin = get("free_margin", s.free_margin);
  s.max_travel = get("max_travel", s.max_travel);
  s.max_travel_tall = get("max_travel_tall", s.max_travel_tall);
  s.max_age = get("max_age", s.max_age);
  s.keep_radius = get("keep_radius", s.keep_radius);
  s.stuck_time = get("stuck_time", s.stuck_time);
  if (s.min_height >= s.max_height || s.min_points < 1 || s.min_hits < 1 || s.min_free < 1) {
    throw std::runtime_error{
            "LowObstacleLayer: need min_height < max_height and positive min_points, min_hits, min_free"};
  }
  obstacles_ = LowObstacles(s);
  global_frame_ = layered_costmap_->getGlobalFrameID();

  rclcpp::SubscriptionOptions options;
  options.callback_group = callback_group_;
  image_sub_ = node->create_subscription<sensor_msgs::msg::Image>(
    topic, rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {
      std::lock_guard<std::mutex> lock(mutex_);
      images_.push_back(std::move(msg));
      if (images_.size() > 20) {      // 2 s: the global costmap updates once per second
        images_.pop_front();
      }
    }, options);
  info_sub_ = node->create_subscription<sensor_msgs::msg::CameraInfo>(
    info_topic, rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
      std::lock_guard<std::mutex> lock(mutex_);
      info_ = std::move(msg);
    }, options);
  pub_ = node->create_publisher<sensor_msgs::msg::PointCloud2>(name_ + "/marked", 1);
  RCLCPP_INFO(
    logger_, "%s: obstacles %.2f-%.2f m high within %.1f m from %s, kept for %.1f m", name_.c_str(),
    s.min_height, s.max_height, s.max_range, topic.c_str(), s.max_travel);
  current_ = true;
}

void LowObstacleLayer::activate()
{
  last_image_ = clock_->now();
  pub_->on_activate();
}

void LowObstacleLayer::deactivate()
{
  pub_->on_deactivate();
  std::lock_guard<std::mutex> lock(mutex_);
  images_.clear();
  obstacles_.clear();
}

void LowObstacleLayer::reset()
{
  cleared_ = true;                // from the thread of a service: handled in updateBounds
}

void LowObstacleLayer::takeImages()
{
  while (true) {
    sensor_msgs::msg::Image::ConstSharedPtr image;
    sensor_msgs::msg::CameraInfo::ConstSharedPtr info;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (images_.empty() || !info_) {
        break;
      }
      image = images_.front();
      info = info_;
    }
    DepthView view;
    try {
      tf2::fromMsg(
        tf_->lookupTransform(
          global_frame_, image->header.frame_id, image->header.stamp,
          tf2::durationFromSec(0.0)).transform, view.global_from_camera);
    } catch (const tf2::ExtrapolationException &) {
      const double age = (clock_->now() - rclcpp::Time(image->header.stamp)).seconds();
      if (age >= 0.0 && age < 1.0) {
        break;                       // the pose may still come: keep it for the next cycle
      }
      std::lock_guard<std::mutex> lock(mutex_);
      if (!images_.empty() && images_.front() == image) {images_.pop_front();}
      continue;
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, 5000, "%s: no pose of the camera: %s", name_.c_str(), e.what());
      break;
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!images_.empty() && images_.front() == image) {images_.pop_front();}
    }
    const size_t pixels = static_cast<size_t>(image->width) * image->height;
    if (pixels == 0 || image->data.size() < pixels * 2 || image->step != image->width * 2) {
      continue;
    }
    view.width = static_cast<int>(image->width);
    view.height = static_cast<int>(image->height);
    view.mm.resize(pixels);
    std::memcpy(view.mm.data(), image->data.data(), pixels * 2);
    // Camera matrix of the big image: pixel u of the small one covers u * f ... u * f + f - 1
    const double f = static_cast<double>(info->width) / view.width;
    view.fx = info->k[0] / f;
    view.fy = info->k[4] / f;
    view.cx = (info->k[2] + 0.5) / f - 0.5;
    view.cy = (info->k[5] + 0.5) / f - 0.5;
    view.stamp = rclcpp::Time(image->header.stamp).seconds();
    obstacles_.add(view);
    last_image_ = clock_->now();
  }
  if ((clock_->now() - last_image_).seconds() > 5.0) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 10000, "%s: no depth images for 5 s, low obstacles are not seen", name_.c_str());
  }
}

void LowObstacleLayer::updateBounds(
  double robot_x, double robot_y, double robot_yaw,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  if (!enabled_) {
    return;
  }
  if (cleared_.exchange(false)) {
    obstacles_.costmapCleared(clock_->now().seconds());
  }
  takeImages();
  std::vector<geometry_msgs::msg::Point> footprint;
  nav2_costmap_2d::transformFootprint(robot_x, robot_y, robot_yaw, getFootprint(), footprint);
  outline_.clear();
  for (const auto & p : footprint) {
    outline_.emplace_back(p.x, p.y);
  }
  obstacles_.forget(clock_->now().seconds(), robot_x, robot_y, robot_yaw, outline_);
  before_ = std::move(cells_);
  cells_ = obstacles_.cells();
  // Also where marks are gone since the last cycle, so that the other layers are applied there again
  for (const auto & cells : {cells_, before_}) {
    for (const auto & c : cells) {
      *min_x = std::min(*min_x, c.first - 0.1);
      *min_y = std::min(*min_y, c.second - 0.1);
      *max_x = std::max(*max_x, c.first + 0.1);
      *max_y = std::max(*max_y, c.second + 0.1);
    }
  }
}

void LowObstacleLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j, int max_i, int max_j)
{
  if (!enabled_) {
    return;
  }
  // All cells of the costmap whose center is in the marked one: the global costmap takes over the
  // resolution of the SLAM map, 3 cm
  const double half = 0.5 * resolution_, cell = master_grid.getResolution();
  const double x0 = master_grid.getOriginX(), y0 = master_grid.getOriginY();
  // The robot is there, so these cells are free, whatever the mark beside it covers
  std::set<std::pair<int, int>> robot;
  if (free_footprint_) {
    std::vector<nav2_costmap_2d::MapLocation> polygon, inside;
    for (const auto & p : outline_) {
      nav2_costmap_2d::MapLocation m;
      if (!master_grid.worldToMap(p.first, p.second, m.x, m.y)) {
        polygon.clear();
        break;
      }
      polygon.push_back(m);
    }
    if (polygon.size() > 2) {
      master_grid.convexFillCells(polygon, inside);
    }
    for (const auto & m : inside) {
      robot.emplace(m.x, m.y);
    }
  }
  for (const auto & c : cells_) {
    const int i0 = std::max(min_i, static_cast<int>(std::ceil((c.first - half - x0) / cell - 0.5)));
    const int j0 = std::max(min_j, static_cast<int>(std::ceil((c.second - half - y0) / cell - 0.5)));
    const int i1 = std::min(max_i, static_cast<int>(std::ceil((c.first + half - x0) / cell - 0.5)));
    const int j1 = std::min(max_j, static_cast<int>(std::ceil((c.second + half - y0) / cell - 0.5)));
    for (int j = j0; j < j1; ++j) {
      for (int i = i0; i < i1; ++i) {
        if (robot.count({i, j}) == 0) {
          master_grid.setCost(i, j, nav2_costmap_2d::LETHAL_OBSTACLE);
        }
      }
    }
  }
  publishMarks();
}

void LowObstacleLayer::publishMarks()
{
  if (!pub_->is_activated() || pub_->get_subscription_count() == 0) {
    return;
  }
  auto msg = std::make_unique<sensor_msgs::msg::PointCloud2>();
  msg->header.frame_id = global_frame_;
  msg->header.stamp = clock_->now();
  sensor_msgs::PointCloud2Modifier modifier(*msg);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(cells_.size());
  sensor_msgs::PointCloud2Iterator<float> x(*msg, "x"), y(*msg, "y"), z(*msg, "z");
  for (const auto & c : cells_) {
    *x = static_cast<float>(c.first);
    *y = static_cast<float>(c.second);
    *z = 0.05f;
    ++x;
    ++y;
    ++z;
  }
  pub_->publish(std::move(msg));
}

}  // namespace low_obstacle_layer

PLUGINLIB_EXPORT_CLASS(low_obstacle_layer::LowObstacleLayer, nav2_costmap_2d::Layer)
