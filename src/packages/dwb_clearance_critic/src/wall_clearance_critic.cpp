// DWB critic "WallClearance": stay away from obstacles where the passage allows it, and drive
// through narrow passages without hesitating.
//
// Absolute obstacle costs (BaseObstacle) punish every trajectory into a narrow passage, so the
// robot turned on the spot in front of it instead of entering. ObstacleFootprint alone scores the
// edge cost, which is a flat "inscribed" within 9 cm of an obstacle, so the robot hugged walls.
// This critic scores the shortfall against a clearance target instead:
//
//   target(p) = min(desired_clearance, clearance of the global plan near p) - tolerance
//   score     = mean over the trajectory's poses of max(0, target(p) - clearance(p)), in cells
//
// clearance = distance from the robot centre to the nearest lethal cell of the local costmap. The
// global plan runs through the middle of passages, so in a passage narrower than 2 x
// desired_clearance the target drops to what the passage allows: staying centred costs nothing,
// cutting towards a wall does. In open space the target is desired_clearance. The centre
// distance does not change when turning in place; collisions stay ObstacleFootprint's job.

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "dwb_core/trajectory_critic.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace dwb_clearance_critic
{

class WallClearanceCritic : public dwb_core::TrajectoryCritic
{
public:
  void onInit() override
  {
    auto node = node_.lock();
    if (!node) {
      throw std::runtime_error{"WallClearanceCritic: failed to lock node"};
    }
    const std::string prefix = dwb_plugin_name_ + "." + name_ + ".";
    desired_ = declare(node, prefix + "desired_clearance", 0.20);
    tolerance_ = declare(node, prefix + "tolerance", 0.02);
    RCLCPP_INFO(
      node->get_logger(), "%s: desired centre clearance %.2f m, tolerance %.2f m, scale %.2f",
      name_.c_str(), desired_, tolerance_, scale_);
  }

  bool prepare(
    const geometry_msgs::msg::Pose2D &, const nav_2d_msgs::msg::Twist2D &,
    const geometry_msgs::msg::Pose2D &, const nav_2d_msgs::msg::Path2D & global_plan) override
  {
    // DWB holds the costmap lock while it prepares and scores the critics
    costmap_ = costmap_ros_->getCostmap();
    nx_ = static_cast<int>(costmap_->getSizeInCellsX());
    ny_ = static_cast<int>(costmap_->getSizeInCellsY());
    res_ = costmap_->getResolution();
    const size_t n = static_cast<size_t>(nx_) * ny_;

    // Distance (m) of every cell to the nearest lethal cell, capped above desired_clearance
    std::vector<int> obstacles;
    const unsigned char * grid = costmap_->getCharMap();
    for (size_t k = 0; k < n; ++k) {
      if (grid[k] == nav2_costmap_2d::LETHAL_OBSTACLE) {
        obstacles.push_back(static_cast<int>(k));
      }
    }
    std::vector<int> site;
    brushfire(obstacles, desired_ + 2.0 * res_, site);
    clearance_.assign(n, static_cast<float>(desired_ + 2.0 * res_));
    for (size_t k = 0; k < n; ++k) {
      if (site[k] >= 0) {
        clearance_[k] = static_cast<float>(cellDistance(static_cast<int>(k), site[k]));
      }
    }

    // Target of every cell: the clearance of the nearest global plan pose, at most desired
    std::vector<int> plan_cells;
    for (const auto & p : global_plan.poses) {
      unsigned int mx, my;
      if (costmap_->worldToMap(p.x, p.y, mx, my)) {
        plan_cells.push_back(static_cast<int>(my) * nx_ + static_cast<int>(mx));
      }
    }
    target_.assign(n, static_cast<float>(desired_ - tolerance_));
    if (!plan_cells.empty()) {
      brushfire(plan_cells, std::numeric_limits<double>::infinity(), site);
      for (size_t k = 0; k < n; ++k) {
        if (site[k] >= 0) {
          target_[k] = static_cast<float>(
            std::min<double>(desired_, clearance_[site[k]]) - tolerance_);
        }
      }
    }
    return true;
  }

  double scoreTrajectory(const dwb_msgs::msg::Trajectory2D & traj) override
  {
    double sum = 0.0;
    int count = 0;
    // The first pose is the robot's current pose, the same for every trajectory
    for (size_t i = 1; i < traj.poses.size(); ++i) {
      unsigned int mx, my;
      if (!costmap_->worldToMap(traj.poses[i].x, traj.poses[i].y, mx, my)) {
        continue;
      }
      const size_t k = static_cast<size_t>(my) * nx_ + mx;
      sum += std::max(0.0f, target_[k] - clearance_[k]);
      ++count;
    }
    return count > 0 ? sum / count / res_ : 0.0;
  }

private:
  static double declare(
    const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node, const std::string & name,
    double value)
  {
    if (!node->has_parameter(name)) {
      node->declare_parameter(name, rclcpp::ParameterValue(value));
    }
    node->get_parameter(name, value);
    return value;
  }

  double cellDistance(int a, int b) const
  {
    return res_ * std::hypot(a % nx_ - b % nx_, a / nx_ - b / nx_);
  }

  // Nearest-source propagation: site[k] = the source cell nearest to cell k (Euclidean), or -1
  // beyond max_dist (m). Approximate where Voronoi regions meet, exact enough at 5 cm cells.
  void brushfire(const std::vector<int> & sources, double max_dist, std::vector<int> & site) const
  {
    const size_t n = static_cast<size_t>(nx_) * ny_;
    site.assign(n, -1);
    std::vector<float> dist(n, std::numeric_limits<float>::infinity());
    std::deque<int> queue;
    for (const int s : sources) {
      site[s] = s;
      dist[s] = 0.0f;
      queue.push_back(s);
    }
    static const int dx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    static const int dy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    while (!queue.empty()) {
      const int c = queue.front();
      queue.pop_front();
      const int cx = c % nx_, cy = c / nx_;
      for (int d = 0; d < 8; ++d) {
        const int x = cx + dx[d], y = cy + dy[d];
        if (x < 0 || y < 0 || x >= nx_ || y >= ny_) {
          continue;
        }
        const int k = y * nx_ + x;
        const float nd = static_cast<float>(cellDistance(k, site[c]));
        if (nd < dist[k] - 1e-6f && nd <= max_dist) {
          dist[k] = nd;
          site[k] = site[c];
          queue.push_back(k);
        }
      }
    }
  }

  double desired_{0.20};
  double tolerance_{0.02};
  nav2_costmap_2d::Costmap2D * costmap_{nullptr};
  int nx_{0}, ny_{0};
  double res_{0.05};
  std::vector<float> clearance_;
  std::vector<float> target_;
};

}  // namespace dwb_clearance_critic

PLUGINLIB_EXPORT_CLASS(dwb_clearance_critic::WallClearanceCritic, dwb_core::TrajectoryCritic)
