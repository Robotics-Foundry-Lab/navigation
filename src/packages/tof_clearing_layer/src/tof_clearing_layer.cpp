#include "tof_clearing_layer/tof_clearing_layer.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/footprint.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/exceptions.h"
#include "tf2/time.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace tof_clearing_layer
{

void ToFClearingLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error{"ToFClearingLayer: failed to lock node"};
  }

  double fov_deg = 45.0;
  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("clear_tof", rclcpp::ParameterValue(clear_tof_));
  declareParameter("clear_footprint", rclcpp::ParameterValue(clear_footprint_));
  declareParameter("topic", rclcpp::ParameterValue(std::string("/pointcloud")));
  declareParameter("min_height", rclcpp::ParameterValue(min_height_));
  declareParameter("max_height", rclcpp::ParameterValue(max_height_));
  declareParameter("height_step", rclcpp::ParameterValue(height_step_));
  declareParameter("range_margin", rclcpp::ParameterValue(range_margin_));
  declareParameter("max_range", rclcpp::ParameterValue(max_range_));
  declareParameter("min_valid_range", rclcpp::ParameterValue(min_valid_range_));
  declareParameter("no_return_free_range", rclcpp::ParameterValue(no_return_free_range_));
  declareParameter("max_frame_age", rclcpp::ParameterValue(max_frame_age_));
  declareParameter("tf_timeout", rclcpp::ParameterValue(tf_timeout_));
  declareParameter("fov_deg", rclcpp::ParameterValue(fov_deg));
  declareParameter("publish_cleared", rclcpp::ParameterValue(publish_cleared_));
  declareParameter("mark_tof", rclcpp::ParameterValue(mark_tof_));
  declareParameter("mark_min_height", rclcpp::ParameterValue(mark_min_height_));
  declareParameter("mark_max_height", rclcpp::ParameterValue(mark_max_height_));
  declareParameter("mark_max_dist", rclcpp::ParameterValue(mark_max_dist_));
  declareParameter("mark_min_hits", rclcpp::ParameterValue(mark_min_hits_));
  declareParameter("mark_persistence", rclcpp::ParameterValue(mark_persistence_));
  declareParameter("clear_lidar", rclcpp::ParameterValue(clear_lidar_));
  declareParameter("scan_topic", rclcpp::ParameterValue(std::string("/scan")));
  declareParameter("lidar_clear_radius", rclcpp::ParameterValue(lidar_clear_radius_));
  declareParameter("lidar_front_exclusion_deg", rclcpp::ParameterValue(lidar_front_exclusion_deg_));
  declareParameter("lidar_range_margin", rclcpp::ParameterValue(lidar_range_margin_));
  declareParameter("lidar_max_age", rclcpp::ParameterValue(lidar_max_age_));

  node->get_parameter(name_ + ".enabled", enabled_);
  node->get_parameter(name_ + ".clear_tof", clear_tof_);
  node->get_parameter(name_ + ".clear_footprint", clear_footprint_);
  node->get_parameter(name_ + ".topic", topic_);
  node->get_parameter(name_ + ".min_height", min_height_);
  node->get_parameter(name_ + ".max_height", max_height_);
  node->get_parameter(name_ + ".height_step", height_step_);
  node->get_parameter(name_ + ".range_margin", range_margin_);
  node->get_parameter(name_ + ".max_range", max_range_);
  node->get_parameter(name_ + ".min_valid_range", min_valid_range_);
  node->get_parameter(name_ + ".no_return_free_range", no_return_free_range_);
  node->get_parameter(name_ + ".max_frame_age", max_frame_age_);
  node->get_parameter(name_ + ".tf_timeout", tf_timeout_);
  node->get_parameter(name_ + ".fov_deg", fov_deg);
  node->get_parameter(name_ + ".publish_cleared", publish_cleared_);
  node->get_parameter(name_ + ".mark_tof", mark_tof_);
  node->get_parameter(name_ + ".mark_min_height", mark_min_height_);
  node->get_parameter(name_ + ".mark_max_height", mark_max_height_);
  node->get_parameter(name_ + ".mark_max_dist", mark_max_dist_);
  node->get_parameter(name_ + ".mark_min_hits", mark_min_hits_);
  node->get_parameter(name_ + ".mark_persistence", mark_persistence_);
  node->get_parameter(name_ + ".clear_lidar", clear_lidar_);
  node->get_parameter(name_ + ".scan_topic", scan_topic_);
  node->get_parameter(name_ + ".lidar_clear_radius", lidar_clear_radius_);
  node->get_parameter(name_ + ".lidar_front_exclusion_deg", lidar_front_exclusion_deg_);
  node->get_parameter(name_ + ".lidar_range_margin", lidar_range_margin_);
  node->get_parameter(name_ + ".lidar_max_age", lidar_max_age_);

  if (max_height_ < min_height_ || height_step_ <= 0.0 || fov_deg <= 0.0 || max_range_ <= 0.0) {
    throw std::runtime_error{
            "ToFClearingLayer: need min_height <= max_height and positive height_step, fov_deg, "
            "max_range"};
  }
  fov_rad_ = fov_deg * M_PI / 180.0;
  if (mark_tof_ && !clear_tof_) {
    throw std::runtime_error{"ToFClearingLayer: mark_tof needs clear_tof (the ToF subscription)"};
  }

  global_frame_ = layered_costmap_->getGlobalFrameID();
  if (!node->get_parameter("robot_base_frame", robot_base_frame_)) {
    robot_base_frame_ = "base_link";
  }

  rclcpp::SubscriptionOptions options;
  options.callback_group = callback_group_;
  if (clear_tof_) {
    sub_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
      topic_, rclcpp::SensorDataQoS(),
      std::bind(&ToFClearingLayer::cloudCallback, this, std::placeholders::_1), options);

    if (publish_cleared_) {
      cleared_pub_ = node->create_publisher<sensor_msgs::msg::PointCloud2>(name_ + "/cleared", 1);
      if (mark_tof_) {
        marked_pub_ = node->create_publisher<sensor_msgs::msg::PointCloud2>(name_ + "/marked", 1);
      }
    }
    RCLCPP_INFO(
      logger_, "%s: ToF clearing from %s, heights %.2f-%.2f m in %s, margin %.2f m, range %.2f m, "
      "no-return free range %.2f m", name_.c_str(), topic_.c_str(), min_height_, max_height_,
      robot_base_frame_.c_str(), range_margin_, max_range_, no_return_free_range_);
  }
  if (clear_lidar_) {
    scan_sub_ = node->create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic_, rclcpp::SensorDataQoS(),
      std::bind(&ToFClearingLayer::scanCallback, this, std::placeholders::_1), options);
    if (publish_cleared_) {
      lidar_cleared_pub_ =
        node->create_publisher<sensor_msgs::msg::PointCloud2>(name_ + "/lidar_cleared", 1);
    }
    RCLCPP_INFO(
      logger_, "%s: lidar clearing from %s within %.2f m of %s, front +-%.0f deg excluded, "
      "margin %.2f m", name_.c_str(), scan_topic_.c_str(), lidar_clear_radius_,
      robot_base_frame_.c_str(), lidar_front_exclusion_deg_, lidar_range_margin_);
  }
  if (mark_tof_) {
    RCLCPP_INFO(
      logger_, "%s: ToF marking of hits %.3f-%.2f m high within %.2f m of %s, after %d frames, "
      "kept %.1f s", name_.c_str(), mark_min_height_, mark_max_height_, mark_max_dist_,
      robot_base_frame_.c_str(), mark_min_hits_, mark_persistence_);
  }
  RCLCPP_INFO(
    logger_, "%s: ToF clearing %s, ToF marking %s, lidar clearing %s, footprint clearing %s",
    name_.c_str(), clear_tof_ ? "on" : "off", mark_tof_ ? "on" : "off",
    clear_lidar_ ? "on" : "off", clear_footprint_ ? "on" : "off");
  current_ = true;
}

void ToFClearingLayer::activate()
{
  for (const auto & pub : {cleared_pub_, lidar_cleared_pub_, marked_pub_}) {
    if (pub) {
      pub->on_activate();
    }
  }
}

void ToFClearingLayer::deactivate()
{
  for (const auto & pub : {cleared_pub_, lidar_cleared_pub_, marked_pub_}) {
    if (pub) {
      pub->on_deactivate();
    }
  }
  reset();
}

void ToFClearingLayer::reset()
{
  std::lock_guard<std::mutex> lock(mutex_);
  frame_.reset();
  scan_.reset();
  marks_.clear();
  has_last_bounds_ = false;
}

void ToFClearingLayer::cloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  // The tof_imager node publishes an organized cloud: one point per zone, row-major
  if (msg->height < 2 || msg->width < 2) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 10000, "%s: expected an organized ToF cloud, got %ux%u",
      name_.c_str(), msg->height, msg->width);
    return;
  }

  auto frame = std::make_shared<Frame>();
  frame->stamp = rclcpp::Time(msg->header.stamp, clock_->get_clock_type());
  frame->frame_id = msg->header.frame_id;
  frame->rows = static_cast<int>(msg->height);
  frame->cols = static_cast<int>(msg->width);
  frame->range.reserve(static_cast<size_t>(frame->rows) * frame->cols);
  try {
    // tof_imager_ros puts the zone at d * (-sin(row angle), sin(column angle), 1), so z is the
    // distance d the sensor reported (the point's length would overstate it by up to ~10 %).
    // NaN (no valid target) stays NaN.
    sensor_msgs::PointCloud2ConstIterator<float> x(*msg, "x"), y(*msg, "y"), z(*msg, "z");
    for (size_t n = 0; n < static_cast<size_t>(frame->rows) * frame->cols; ++n, ++x, ++y, ++z) {
      frame->range.push_back(*z);
      if (std::isfinite(*x) && std::isfinite(*y) && std::isfinite(*z) && *z >= min_valid_range_) {
        frame->hits.emplace_back(*x, *y, *z);
      }
    }
  } catch (const std::runtime_error & e) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 10000, "%s: bad ToF cloud: %s", name_.c_str(), e.what());
    return;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  frame_ = std::move(frame);
}

void ToFClearingLayer::scanCallback(sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  scan_ = std::move(msg);
}

void ToFClearingLayer::updateBounds(
  double robot_x, double robot_y, double robot_yaw,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  if (!enabled_) {
    return;
  }
  if (clear_footprint_) {
    nav2_costmap_2d::transformFootprint(
      robot_x, robot_y, robot_yaw, getFootprint(), transformed_footprint_);
  }
  // Square around the robot that holds what this layer clears: the ToF view (sensor ~0.1 m ahead
  // of base_link) and/or the footprint. Last cycle's square is added too, so cells cleared there
  // are recomputed once nobody clears them.
  double reach = 0.0;
  if (clear_footprint_) {
    for (const auto & p : getFootprint()) {
      reach = std::max(reach, std::hypot(p.x, p.y));
    }
    reach += 0.1;
  }
  if (clear_tof_) {
    reach = std::max(reach, max_range_ + 0.3);
  }
  if (clear_lidar_) {
    reach = std::max(reach, lidar_clear_radius_ + 0.1);
  }
  const double x0 = robot_x - reach, y0 = robot_y - reach;
  const double x1 = robot_x + reach, y1 = robot_y + reach;
  *min_x = std::min(*min_x, x0);
  *min_y = std::min(*min_y, y0);
  *max_x = std::max(*max_x, x1);
  *max_y = std::max(*max_y, y1);
  if (has_last_bounds_) {
    *min_x = std::min(*min_x, last_min_x_);
    *min_y = std::min(*min_y, last_min_y_);
    *max_x = std::max(*max_x, last_max_x_);
    *max_y = std::max(*max_y, last_max_y_);
  }
  // Marks may be left behind a moving robot: keep their cells in the update area
  for (const auto & m : marks_) {
    *min_x = std::min(*min_x, m.second.wx - 0.05);
    *min_y = std::min(*min_y, m.second.wy - 0.05);
    *max_x = std::max(*max_x, m.second.wx + 0.05);
    *max_y = std::max(*max_y, m.second.wy + 0.05);
  }
  last_min_x_ = x0;
  last_min_y_ = y0;
  last_max_x_ = x1;
  last_max_y_ = y1;
  has_last_bounds_ = true;
}

bool ToFClearingLayer::pointFree(const tf2::Vector3 & q, const Frame & frame) const
{
  // ToF frame: z along the boresight; rows are spread over x, columns over y (as tof_imager_ros
  // places the points: x = -d sin(row angle), y = d sin(column angle), z = d)
  if (q.z() <= 1e-3) {
    return false;
  }
  const double half_fov = 0.5 * fov_rad_;
  const int i = static_cast<int>(std::floor(
      (std::atan2(-q.x(), q.z()) + half_fov) / (fov_rad_ / frame.rows)));
  const int j = static_cast<int>(std::floor(
      (std::atan2(q.y(), q.z()) + half_fov) / (fov_rad_ / frame.cols)));
  if (i < 0 || i >= frame.rows || j < 0 || j >= frame.cols) {
    return false;  // outside the field of view: unknown
  }

  double range = frame.range[static_cast<size_t>(i) * frame.cols + j];
  if (std::isnan(range)) {
    if (no_return_free_range_ <= 0.0) {
      return false;  // no valid target: unknown (could be a dark or weakly reflecting object)
    }
    range = no_return_free_range_;
  } else if (range < min_valid_range_) {
    return false;  // something touches the sensor's view (lens, housing): unknown
  }
  // The zone reports its closest target, so its cone is empty up to the measured range
  return q.length() + range_margin_ <= range;
}

void ToFClearingLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j, int max_i, int max_j)
{
  if (!enabled_) {
    return;
  }
  Cells tof_free;
  if (clear_tof_) {
    clearByToF(master_grid, min_i, min_j, max_i, max_j, tof_free);
    publishCleared(cleared_pub_, tof_free);
  }
  if (clear_lidar_) {
    Cells cleared;
    clearByLidar(master_grid, min_i, min_j, max_i, max_j, cleared);
    publishCleared(lidar_cleared_pub_, cleared);
  }
  if (mark_tof_) {
    // After the clearing, so the lidar (which looks over low objects) cannot remove ToF marks
    markByToF(master_grid, tof_free);
  }
  if (clear_footprint_ && !transformed_footprint_.empty()) {
    // The robot occupies its footprint, so marks there (also our own) are ghosts
    master_grid.setConvexPolygonCost(transformed_footprint_, nav2_costmap_2d::FREE_SPACE);
  }
}

std::pair<long, long> ToFClearingLayer::cellKey(double wx, double wy) const
{
  const double res = layered_costmap_->getCostmap()->getResolution();
  return {static_cast<long>(std::floor(wx / res)), static_cast<long>(std::floor(wy / res))};
}

void ToFClearingLayer::markByToF(
  nav2_costmap_2d::Costmap2D & master_grid, const Cells & verified_free)
{
  const rclcpp::Time now = clock_->now();
  std::shared_ptr<const Frame> frame;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    frame = frame_;
  }

  // New frame: count its low hits near the robot, once per cell
  if (frame && frame->stamp > last_marked_stamp_ &&
    std::fabs((now - frame->stamp).seconds()) <= max_frame_age_)
  {
    try {
      const tf2::Duration timeout = tf2::durationFromSec(tf_timeout_);
      tf2::Transform global_from_tof, base_from_tof;
      tf2::fromMsg(
        tf_->lookupTransform(global_frame_, frame->frame_id, frame->stamp, timeout).transform,
        global_from_tof);
      tf2::fromMsg(
        tf_->lookupTransform(robot_base_frame_, frame->frame_id, frame->stamp, timeout).transform,
        base_from_tof);
      std::vector<std::pair<long, long>> seen;
      for (const auto & q : frame->hits) {
        const tf2::Vector3 b = base_from_tof * q;
        if (b.z() < mark_min_height_ || b.z() > mark_max_height_ ||
          std::hypot(b.x(), b.y()) > mark_max_dist_)
        {
          continue;
        }
        const tf2::Vector3 g = global_from_tof * q;
        const auto key = cellKey(g.x(), g.y());
        if (std::find(seen.begin(), seen.end(), key) != seen.end()) {
          continue;
        }
        seen.push_back(key);
        Mark & m = marks_[key];
        m.wx = g.x();
        m.wy = g.y();
        m.hits += 1;
        m.last_hit = frame->stamp;
      }
      last_marked_stamp_ = frame->stamp;
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, 5000, "%s: no transform for the ToF frame, not marking: %s",
        name_.c_str(), e.what());
    }
  }

  // Forget old marks and those in cells the ToF now sees through
  std::vector<unsigned int> free_index;
  free_index.reserve(verified_free.size());
  for (const auto & c : verified_free) {
    unsigned int i, j;
    if (master_grid.worldToMap(c.first, c.second, i, j)) {
      free_index.push_back(master_grid.getIndex(i, j));
    }
  }
  std::sort(free_index.begin(), free_index.end());
  Cells marked;
  for (auto it = marks_.begin(); it != marks_.end(); ) {
    unsigned int i, j;
    const bool in_map = master_grid.worldToMap(it->second.wx, it->second.wy, i, j);
    if ((now - it->second.last_hit).seconds() > mark_persistence_ ||
      (in_map && std::binary_search(
        free_index.begin(), free_index.end(), master_grid.getIndex(i, j))))
    {
      it = marks_.erase(it);
      continue;
    }
    if (in_map && it->second.hits >= mark_min_hits_) {
      master_grid.setCost(i, j, nav2_costmap_2d::LETHAL_OBSTACLE);
      marked.emplace_back(it->second.wx, it->second.wy);
    }
    ++it;
  }
  publishCleared(marked_pub_, marked);
}

void ToFClearingLayer::clearByLidar(
  nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j, int max_i, int max_j,
  Cells & cleared)
{
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    scan = scan_;
  }
  if (!scan || scan->ranges.empty() || scan->angle_increment <= 0.0f) {
    return;
  }
  const rclcpp::Time stamp(scan->header.stamp, clock_->get_clock_type());
  const double age = (clock_->now() - stamp).seconds();
  if (std::fabs(age) > lidar_max_age_) {
    RCLCPP_DEBUG_THROTTLE(
      logger_, *clock_, 5000, "%s: newest scan is %.2f s old, not clearing", name_.c_str(), age);
    return;
  }

  tf2::Transform laser_from_global, base_from_global;
  try {
    const tf2::Duration timeout = tf2::durationFromSec(tf_timeout_);
    tf2::fromMsg(
      tf_->lookupTransform(scan->header.frame_id, global_frame_, stamp, timeout).transform,
      laser_from_global);
    tf2::fromMsg(
      tf_->lookupTransform(robot_base_frame_, global_frame_, stamp, timeout).transform,
      base_from_global);
  } catch (const tf2::TransformException & e) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 5000, "%s: no transform for the scan, not lidar clearing: %s",
      name_.c_str(), e.what());
    return;
  }
  const tf2::Transform global_from_base = base_from_global.inverse();
  const tf2::Vector3 robot = global_from_base.getOrigin();
  const double base_z = robot.z();
  const double laser_z = laser_from_global.inverse().getOrigin().z();
  const int n = static_cast<int>(scan->ranges.size());
  const double front = lidar_front_exclusion_deg_ * M_PI / 180.0;

  // A point is verified free if the beams around its bearing (laser frame) all returned a hit
  // beyond it + margin. No return (inf/NaN, also the masked antenna sector) means unknown.
  auto seen_through = [&](double wx, double wy) {
      const tf2::Vector3 l = laser_from_global * tf2::Vector3(wx, wy, laser_z);
      const double d = std::hypot(l.x(), l.y());
      double a = std::atan2(l.y(), l.x()) - scan->angle_min;
      a = std::fmod(a, 2.0 * M_PI);
      if (a < 0.0) {
        a += 2.0 * M_PI;
      }
      const int k = static_cast<int>(std::lround(a / scan->angle_increment));
      for (int b = k - 1; b <= k + 1; ++b) {
        if (b < 0 || b >= n) {
          return false;
        }
        const float r = scan->ranges[b];
        if (!std::isfinite(r) || r < scan->range_min || r < d + lidar_range_margin_) {
          return false;
        }
      }
      return true;
    };

  int i0, j0, i1, j1;
  master_grid.worldToMapEnforceBounds(
    robot.x() - lidar_clear_radius_, robot.y() - lidar_clear_radius_, i0, j0);
  master_grid.worldToMapEnforceBounds(
    robot.x() + lidar_clear_radius_, robot.y() + lidar_clear_radius_, i1, j1);
  i0 = std::max(i0, min_i);
  j0 = std::max(j0, min_j);
  i1 = std::min(i1, max_i - 1);
  j1 = std::min(j1, max_j - 1);

  const double half = 0.5 * master_grid.getResolution();
  const double offsets[5][2] = {{0.0, 0.0}, {-half, -half}, {half, -half}, {-half, half},
    {half, half}};
  for (int j = j0; j <= j1; ++j) {
    for (int i = i0; i <= i1; ++i) {
      if (master_grid.getCost(i, j) == nav2_costmap_2d::FREE_SPACE) {
        continue;
      }
      double wx, wy;
      master_grid.mapToWorld(i, j, wx, wy);
      const tf2::Vector3 b = base_from_global * tf2::Vector3(wx, wy, base_z);
      if (std::hypot(b.x(), b.y()) > lidar_clear_radius_ ||
        std::fabs(std::atan2(b.y(), b.x())) < front)
      {
        continue;
      }
      bool free = true;
      for (const auto & off : offsets) {
        if (!seen_through(wx + off[0], wy + off[1])) {
          free = false;
          break;
        }
      }
      if (free) {
        master_grid.setCost(i, j, nav2_costmap_2d::FREE_SPACE);
        cleared.emplace_back(wx, wy);
      }
    }
  }
}

void ToFClearingLayer::clearByToF(
  nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j, int max_i, int max_j,
  Cells & cleared)
{
  std::shared_ptr<const Frame> frame;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    frame = frame_;
  }
  if (!frame) {
    return;
  }
  const double age = (clock_->now() - frame->stamp).seconds();
  if (std::fabs(age) > max_frame_age_) {
    RCLCPP_DEBUG_THROTTLE(
      logger_, *clock_, 5000, "%s: newest ToF frame is %.2f s old, not clearing",
      name_.c_str(), age);
    return;
  }

  // Poses at the frame's stamp: a moving robot would otherwise clear the wrong cells
  tf2::Transform tof_from_global, base_from_global;
  try {
    const tf2::Duration timeout = tf2::durationFromSec(tf_timeout_);
    tf2::fromMsg(
      tf_->lookupTransform(frame->frame_id, global_frame_, frame->stamp, timeout).transform,
      tof_from_global);
    tf2::fromMsg(
      tf_->lookupTransform(robot_base_frame_, global_frame_, frame->stamp, timeout).transform,
      base_from_global);
  } catch (const tf2::TransformException & e) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 5000, "%s: no transform for the ToF frame, not clearing: %s",
      name_.c_str(), e.what());
    return;
  }
  const tf2::Transform tof_from_base = tof_from_global * base_from_global.inverse();
  const tf2::Vector3 sensor_in_base = tof_from_base.inverse().getOrigin();
  const tf2::Vector3 sensor_in_global = tof_from_global.inverse().getOrigin();
  const double base_z = base_from_global.inverse().getOrigin().z();

  std::vector<double> heights;
  for (double h = min_height_; h < max_height_ - 1e-6; h += height_step_) {
    heights.push_back(h);
  }
  heights.push_back(max_height_);

  // Cells within max_range of the sensor, inside the region the costmap is updating
  int i0, j0, i1, j1;
  master_grid.worldToMapEnforceBounds(
    sensor_in_global.x() - max_range_, sensor_in_global.y() - max_range_, i0, j0);
  master_grid.worldToMapEnforceBounds(
    sensor_in_global.x() + max_range_, sensor_in_global.y() + max_range_, i1, j1);
  i0 = std::max(i0, min_i);
  j0 = std::max(j0, min_j);
  i1 = std::min(i1, max_i - 1);
  j1 = std::min(j1, max_j - 1);

  const double half = 0.5 * master_grid.getResolution();
  const double offsets[5][2] = {{0.0, 0.0}, {-half, -half}, {half, -half}, {-half, half},
    {half, half}};

  for (int j = j0; j <= j1; ++j) {
    for (int i = i0; i <= i1; ++i) {
      double wx, wy;
      master_grid.mapToWorld(i, j, wx, wy);

      // Quick reject: cell centre behind the sensor or beyond max_range
      const tf2::Vector3 centre = base_from_global * tf2::Vector3(wx, wy, base_z);
      const double dx = centre.x() - sensor_in_base.x();
      const double dy = centre.y() - sensor_in_base.y();
      if (dx <= 0.0 || std::hypot(dx, dy) > max_range_) {
        continue;
      }

      // Centre and corners, every height in the band: all must be verified free
      bool free = true;
      for (const auto & off : offsets) {
        const tf2::Vector3 p = base_from_global * tf2::Vector3(wx + off[0], wy + off[1], base_z);
        for (const double h : heights) {
          if (!pointFree(tof_from_base * tf2::Vector3(p.x(), p.y(), h), *frame)) {
            free = false;
            break;
          }
        }
        if (!free) {
          break;
        }
      }
      if (free) {
        master_grid.setCost(i, j, nav2_costmap_2d::FREE_SPACE);
        cleared.emplace_back(wx, wy);
      }
    }
  }
}

void ToFClearingLayer::publishCleared(const std::shared_ptr<CloudPub> & pub, const Cells & cells)
{
  if (!pub || !pub->is_activated() || pub->get_subscription_count() == 0) {
    return;
  }
  sensor_msgs::msg::PointCloud2 msg;
  msg.header.frame_id = global_frame_;
  msg.header.stamp = clock_->now();
  sensor_msgs::PointCloud2Modifier modifier(msg);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(cells.size());
  sensor_msgs::PointCloud2Iterator<float> x(msg, "x"), y(msg, "y"), z(msg, "z");
  for (const auto & c : cells) {
    *x = static_cast<float>(c.first);
    *y = static_cast<float>(c.second);
    *z = 0.0f;
    ++x;
    ++y;
    ++z;
  }
  pub->publish(msg);
}

}  // namespace tof_clearing_layer

PLUGINLIB_EXPORT_CLASS(tof_clearing_layer::ToFClearingLayer, nav2_costmap_2d::Layer)
