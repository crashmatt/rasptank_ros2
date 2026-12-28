// Turns the simulated scan of the ultrasonic cone into the message of the real rangefinder.
#include <algorithm>
#include <limits>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/range.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("scan_to_range");
  auto pub = node->create_publisher<sensor_msgs::msg::Range>("/ultrasonic/range", 10);
  auto sub = node->create_subscription<sensor_msgs::msg::LaserScan>(
    "/sim/ultrasonic", 10, [&](const sensor_msgs::msg::LaserScan & scan) {
      sensor_msgs::msg::Range r;
      r.header.stamp = scan.header.stamp;
      r.header.frame_id = "ultrasonic_link";
      r.radiation_type = sensor_msgs::msg::Range::ULTRASOUND;
      r.field_of_view = 0.26;
      r.min_range = scan.range_min;
      r.max_range = scan.range_max;
      r.range = std::numeric_limits<float>::infinity();
      for (float v : scan.ranges) {r.range = std::min(r.range, v);}
      pub->publish(r);
    });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
