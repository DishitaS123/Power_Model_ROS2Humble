#include "sim_time_publisher.h"

SimTimePublisher::SimTimePublisher()
: Node("sim_time_publisher"), last_msg_time_(0.0)
{
  // Declare and get parameters
  this->declare_parameter("use_clock_multiplier", false);
  use_clock_multiplier_ = this->get_parameter("use_clock_multiplier").as_bool();

  this->declare_parameter("clock_multiplier", 1.0);
  clock_multiplier_ = this->get_parameter("clock_multiplier").as_double();

  this->declare_parameter("clock_rate", 1.0);
  double clock_rate = this->get_parameter("clock_rate").as_double();

  time_publisher_ = this->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);

  auto timer_period = std::chrono::duration<double>(1.0 / clock_rate);
  timer_ = this->create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(timer_period),
    std::bind(&SimTimePublisher::timer_callback, this));

  reference_time_ = std::chrono::steady_clock::now();
}

// Callback for incoming clock messages to sync time
void SimTimePublisher::in_clock_callback(const rosgraph_msgs::msg::Clock::SharedPtr msg)
{
  last_msg_time_ = msg->clock.sec + msg->clock.nanosec * 1e-9;
  reference_time_ = std::chrono::steady_clock::now();
}

// Schedules how often we send message about simulated clock time
void SimTimePublisher::timer_callback()
{
  double msg_time = 0.0;

  auto now = std::chrono::steady_clock::now();
  std::chrono::duration<double> elapsed = now - reference_time_;

  if (use_clock_multiplier_) {
    msg_time = elapsed.count() * clock_multiplier_;
  } else {
    msg_time = elapsed.count();
  }

  int32_t seconds = static_cast<int32_t>(msg_time);
  uint32_t nanoseconds = static_cast<uint32_t>((msg_time - seconds) * 1e9);

  auto msg = rosgraph_msgs::msg::Clock();

  msg.clock.sec = seconds;
  msg.clock.nanosec = nanoseconds;

  time_publisher_->publish(msg);
}
