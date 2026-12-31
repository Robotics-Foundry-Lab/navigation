#include "low_obstacle_layer/low_obstacles.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace low_obstacle_layer
{

std::vector<uint16_t> reduceDepth(
  const uint8_t * data, int width, int height, size_t step, int factor)
{
  const int w = width / factor, h = height / factor;
  std::vector<uint16_t> out(static_cast<size_t>(w) * h, 0);
  std::vector<uint16_t> block;
  std::vector<std::vector<uint16_t>> rows(factor, std::vector<uint16_t>(width));
  block.reserve(static_cast<size_t>(factor) * factor);
  const size_t needed = std::max(3, factor * factor / 4);
  for (int v = 0; v < h; ++v) {
    for (int k = 0; k < factor; ++k) {
      std::memcpy(
        rows[k].data(), data + (static_cast<size_t>(v) * factor + k) * step,
        static_cast<size_t>(width) * sizeof(uint16_t));
    }
    for (int u = 0; u < w; ++u) {
      block.clear();
      for (const auto & r : rows) {
        for (int k = 0; k < factor; ++k) {
          const uint16_t d = r[u * factor + k];
          if (d != 0) {
            block.push_back(d);
          }
        }
      }
      if (block.size() >= needed) {
        std::nth_element(block.begin(), block.begin() + 2, block.end());
        out[static_cast<size_t>(v) * w + u] = block[2];
      }
    }
  }
  return out;
}

void LowObstacles::add(const DepthView & view)
{
  // The optical axis is z. The pose of the robot is flat, so only the camera mount changes this angle
  const double tilt = std::asin(
    std::max(-1.0, std::min(1.0, view.global_from_camera.getBasis()[2][2])));
  if (has_tilt_ && std::fabs(tilt - tilt_) > settings_.max_tilt_change) {
    marks_.clear();
  }
  has_tilt_ = true;
  tilt_ = tilt;

  struct Seen
  {
    int points{0};
    int tall{0};
    double top{0.0};
  };
  std::map<Cell, Seen> seen;
  const tf2::Vector3 eye = view.global_from_camera.getOrigin();
  for (int v = 0; v < view.height; ++v) {
    for (int u = 0; u < view.width; ++u) {
      const uint16_t mm = view.mm[static_cast<size_t>(v) * view.width + u];
      if (mm == 0) {
        continue;
      }
      const double z = 0.001 * mm;
      const tf2::Vector3 p = view.global_from_camera *
        tf2::Vector3((u - view.cx) / view.fx * z, (v - view.cy) / view.fy * z, z);
      if (p.z() < settings_.min_height || p.z() > settings_.max_height ||
        std::hypot(p.x() - eye.x(), p.y() - eye.y()) > settings_.max_range)
      {
        continue;
      }
      Seen & s = seen[{static_cast<long>(std::floor(p.x() / settings_.resolution)),
          static_cast<long>(std::floor(p.y() / settings_.resolution))}];
      ++s.points;
      if (p.z() >= settings_.lidar_height) {
        ++s.tall;
      } else {
        s.top = std::max(s.top, p.z());
      }
    }
  }

  for (const auto & [cell, s] : seen) {
    if (s.points < settings_.min_points) {
      continue;
    }
    Mark & m = marks_[cell];
    ++m.hits;
    m.tall += s.tall >= settings_.min_points;
    m.free = 0;
    m.top = std::max(m.top, s.top);
    m.last_hit = view.stamp;
    m.travel = travel_;
  }
  for (auto it = marks_.begin(); it != marks_.end(); ) {
    if (seen.count(it->first) == 0 && seenThrough(it->first, it->second, view)) {
      if (++it->second.free >= settings_.min_free) {
        it = marks_.erase(it);
        continue;
      }
    }
    ++it;
  }
}

bool LowObstacles::seenThrough(const Cell & cell, const Mark & mark, const DepthView & view) const
{
  // Every part of the cell has to be in the image with something farther away behind it. A ray that
  // passes above a low thing says nothing about it, and neither does a pixel without a measurement.
  const tf2::Transform camera_from_global = view.global_from_camera.inverse();
  const double top = std::max(mark.top, settings_.min_height);
  for (const double h : {settings_.min_height, 0.5 * (settings_.min_height + top), top}) {
    for (const auto & [a, b] : {std::pair<double, double>{0.5, 0.5}, {0.1, 0.1}, {0.9, 0.1},
        {0.1, 0.9}, {0.9, 0.9}})
    {
      const tf2::Vector3 p = camera_from_global * tf2::Vector3(
        (cell.first + a) * settings_.resolution, (cell.second + b) * settings_.resolution, h);
      if (p.z() < 0.1) {
        return false;
      }
      const int u = static_cast<int>(std::lround(p.x() / p.z() * view.fx + view.cx));
      const int v = static_cast<int>(std::lround(p.y() / p.z() * view.fy + view.cy));
      if (u < 0 || u >= view.width || v < 0 || v >= view.height) {
        return false;
      }
      const uint16_t mm = view.mm[static_cast<size_t>(v) * view.width + u];
      if (mm == 0 || 0.001 * mm < p.z() + settings_.free_margin) {
        return false;
      }
    }
  }
  return true;
}

void LowObstacles::costmapCleared(double now)
{
  if (now - clears_last_ > 10.0 || now < clears_last_) {
    clears_begin_ = now;
  }
  clears_last_ = now;
  if (now - clears_begin_ >= settings_.stuck_time) {
    marks_.clear();
    clears_begin_ = now;
  }
}

void LowObstacles::forget(
  double now, double robot_x, double robot_y, double robot_yaw,
  const std::vector<std::pair<double, double>> & footprint)
{
  if (has_pose_ && std::hypot(robot_x - x_, robot_y - y_) > 1.0) {
    marks_.clear();               // a new map: the robot does not jump that far
  } else if (has_pose_) {
    travel_ += std::hypot(robot_x - x_, robot_y - y_) +
      0.2 * std::fabs(std::remainder(robot_yaw - yaw_, 2.0 * M_PI));
  }
  has_pose_ = true;
  x_ = robot_x;
  y_ = robot_y;
  yaw_ = robot_yaw;
  for (auto it = marks_.begin(); it != marks_.end(); ) {
    const double x = (it->first.first + 0.5) * settings_.resolution;
    const double y = (it->first.second + 0.5) * settings_.resolution;
    bool left = footprint.size() > 2, right = left;
    for (size_t i = 0; i < footprint.size(); ++i) {
      const auto & a = footprint[i];
      const auto & b = footprint[(i + 1) % footprint.size()];
      const double side =
        (b.first - a.first) * (y - a.second) - (b.second - a.second) * (x - a.first);
      left = left && side >= 0.0;
      right = right && side <= 0.0;
    }
    const double max_travel =
      2 * it->second.tall < it->second.hits ? settings_.max_travel : settings_.max_travel_tall;
    if (now - it->second.last_hit > settings_.max_age ||
      travel_ - it->second.travel > max_travel || left || right ||
      std::hypot(x - robot_x, y - robot_y) > settings_.keep_radius)
    {
      it = marks_.erase(it);
    } else {
      ++it;
    }
  }
}

std::vector<std::pair<double, double>> LowObstacles::cells() const
{
  std::vector<std::pair<double, double>> out;
  for (const auto & [cell, m] : marks_) {
    if (m.hits >= settings_.min_hits) {
      out.emplace_back(
        (cell.first + 0.5) * settings_.resolution, (cell.second + 0.5) * settings_.resolution);
    }
  }
  return out;
}

}  // namespace low_obstacle_layer
