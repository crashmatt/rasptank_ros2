// Publishes the ultrasonic rangefinder as sensor_msgs/Range on ~/range.
//
// Nothing in range is published as +inf (REP 117). When the sensor doesn't answer at all, nothing is
// published and a warning is logged, so a dead sensor can't look like a clear path.
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>

#include "rasptank_hardware/ultrasonic.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/range.hpp"

#ifdef RASPTANK_HAVE_LGPIO
#include <lgpio.h>
#endif

namespace rasptank_hardware
{

#ifdef RASPTANK_HAVE_LGPIO
class Rangefinder
{
public:
  Rangefinder(int chip, int trigger, int echo)
  : trigger_(trigger), echo_(echo)
  {
    handle_ = lgGpiochipOpen(chip);
    require(handle_, "cannot open gpiochip" + std::to_string(chip));
    try {
      require(lgGpioClaimOutput(handle_, 0, trigger_, 0), "trigger pin");
      require(lgGpioSetAlertsFunc(handle_, echo_, &Rangefinder::on_edges, this), "echo pin");
      require(
        lgGpioClaimAlert(handle_, 0, LG_BOTH_EDGES, echo_, -1),
        "echo pin (if it is GPIO 8, set dtparam=spi=off in /boot/firmware/config.txt)");
    } catch (...) {
      lgGpiochipClose(handle_);
      throw;
    }
  }
  ~Rangefinder() {lgGpiochipClose(handle_);}
  Rangefinder(const Rangefinder &) = delete;
  Rangefinder & operator=(const Rangefinder &) = delete;

  // Pings and returns the echo pulse length in s. A pulse still running after max_pulse_s counts as
  // that long. Returns nothing if the sensor doesn't answer or is still busy with the last ping.
  std::optional<double> ping(double max_pulse_s)
  {
    if (lgGpioRead(handle_, echo_) != 0) {
      return std::nullopt;
    }
    std::unique_lock<std::mutex> lock(mutex_);
    rise_ns_ = fall_ns_ = 0;
    lgGpioWrite(handle_, trigger_, 1);
    lguSleep(12e-6);
    lgGpioWrite(handle_, trigger_, 0);
    const auto wait = std::chrono::duration<double>(max_pulse_s + 0.005);
    done_.wait_for(lock, wait, [this] {return fall_ns_ != 0;});
    if (rise_ns_ == 0) {
      return std::nullopt;
    }
    return fall_ns_ ? (fall_ns_ - rise_ns_) * 1e-9 : max_pulse_s;
  }

private:
  static void require(int result, const std::string & what)
  {
    if (result < 0) {
      throw std::runtime_error(what + ": " + lguErrorText(result));
    }
  }

  // Runs in lgpio's thread. The timestamps come from the kernel, so load doesn't affect them.
  static void on_edges(int count, lgGpioAlert_p edges, void * user)
  {
    auto & self = *static_cast<Rangefinder *>(user);
    std::lock_guard<std::mutex> lock(self.mutex_);
    for (int i = 0; i < count; ++i) {
      const auto & e = edges[i].report;
      if (e.level == 1) {
        self.rise_ns_ = e.timestamp;
        self.fall_ns_ = 0;
      } else if (e.level == 0 && self.rise_ns_ != 0) {
        self.fall_ns_ = e.timestamp;
      }
    }
    self.done_.notify_one();
  }

  int handle_ = -1;
  int trigger_;
  int echo_;
  std::mutex mutex_;
  std::condition_variable done_;
  uint64_t rise_ns_ = 0;
  uint64_t fall_ns_ = 0;
};
#else
class Rangefinder
{
public:
  Rangefinder(int, int, int) {throw std::runtime_error("built without liblgpio-dev");}
  std::optional<double> ping(double) {return std::nullopt;}
};
#endif

class UltrasonicNode : public rclcpp::Node
{
public:
  UltrasonicNode()
  : Node("ultrasonic")
  {
    const bool mock = declare_parameter("mock_hardware", false);
    const int chip = declare_parameter("gpio_chip", 0);
    const int trigger = declare_parameter("pin_trigger", 11);
    const int echo = declare_parameter("pin_echo", 8);
    const double rate = declare_parameter("rate", 10.0);
    range_.min_range = declare_parameter("min_range", 0.02);
    range_.max_range = declare_parameter("max_range", 4.0);
    range_.field_of_view = declare_parameter("field_of_view", 0.26);
    range_.header.frame_id = declare_parameter("frame_id", std::string("ultrasonic_link"));
    range_.radiation_type = sensor_msgs::msg::Range::ULTRASOUND;
    // Closer pings than about 60 ms can hear each other's echoes.
    if (!(rate > 0.0 && rate <= 16.0)) {
      throw std::invalid_argument("rate must be above 0 and at most 16 Hz");
    }
    if (!mock) {
      sensor_ = std::make_unique<Rangefinder>(chip, trigger, echo);
    }
    RCLCPP_INFO(get_logger(), "%s", mock ? "MOCK hardware" : "ultrasonic rangefinder ready");
    publisher_ = create_publisher<sensor_msgs::msg::Range>("~/range", 10);
    timer_ = rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration::from_seconds(1.0 / rate), [this] {measure();});
  }

private:
  void measure()
  {
    range_.header.stamp = now();
    if (!sensor_) {
      range_.range = 1.0;
      publisher_->publish(range_);
      return;
    }
    const auto pulse = sensor_->ping(1.1 * 2.0 * range_.max_range / SPEED_OF_SOUND);
    if (!pulse) {
      if (++silent_ >= 5) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000, "no answer from the rangefinder, check its cable");
      }
      return;
    }
    silent_ = 0;
    range_.range = echo_to_range(*pulse, range_.min_range, range_.max_range);
    publisher_->publish(range_);
  }

  std::unique_ptr<Rangefinder> sensor_;
  sensor_msgs::msg::Range range_;
  rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  int silent_ = 0;
};

}  // namespace rasptank_hardware

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::spin(std::make_shared<rasptank_hardware::UltrasonicNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("ultrasonic"), "%s", e.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
