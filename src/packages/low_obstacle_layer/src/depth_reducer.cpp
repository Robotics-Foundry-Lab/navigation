// Publishes a small version of the depth image for the costmaps.
//
// nvblox's point cloud of the depth image, which the costmap used before, has 3.2 MB: 50 datagrams, sent
// best effort. In the simulation, 2 of 29 arrived, and low obstacles were hardly ever marked. 160 x 120
// pixels are 38 kB and fit into one datagram. Runs in nvblox's container, next to the camera.

#include <memory>
#include <string>

#include "low_obstacle_layer/low_obstacles.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace low_obstacle_layer
{

class DepthReducer : public rclcpp::Node
{
public:
  explicit DepthReducer(const rclcpp::NodeOptions & options)
  : Node("depth_reducer", options),
    factor_(static_cast<int>(declare_parameter("factor", 4))),
    period_(1.0 / declare_parameter("rate", 10.0))
  {
    pub_ = create_publisher<sensor_msgs::msg::Image>("~/depth", rclcpp::SensorDataQoS());
    sub_ = create_subscription<sensor_msgs::msg::Image>(
      "depth", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {onDepth(*msg);});
  }

private:
  void onDepth(const sensor_msgs::msg::Image & msg)
  {
    const double stamp = rclcpp::Time(msg.header.stamp).seconds();
    // 0.8: at exactly the wanted period, jitter would skip to the next image. Backwards: new clock
    if (stamp >= last_ && stamp - last_ < 0.8 * period_) {
      return;
    }
    if (msg.encoding != "16UC1" && msg.encoding != "mono16") {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 10000, "Expected depth in mm (16UC1), got %s", msg.encoding.c_str());
      return;
    }
    if (msg.step < msg.width * 2 || msg.data.size() < static_cast<size_t>(msg.step) * msg.height) {
      return;
    }
    last_ = stamp;
    auto out = std::make_unique<sensor_msgs::msg::Image>();
    out->header = msg.header;
    out->encoding = "16UC1";
    out->width = msg.width / factor_;
    out->height = msg.height / factor_;
    out->step = out->width * 2;
    const auto small = reduceDepth(
      msg.data.data(), static_cast<int>(msg.width), static_cast<int>(msg.height), msg.step, factor_);
    const auto * bytes = reinterpret_cast<const uint8_t *>(small.data());
    out->data.assign(bytes, bytes + small.size() * 2);
    pub_->publish(std::move(out));
  }

  int factor_;
  double period_;
  double last_{-1.0};
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
};

}  // namespace low_obstacle_layer

RCLCPP_COMPONENTS_REGISTER_NODE(low_obstacle_layer::DepthReducer)
