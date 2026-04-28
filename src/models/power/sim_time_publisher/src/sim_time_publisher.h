#ifndef SIM_TIME_PUBLISHER_H
#define SIM_TIME_PUBLISHER_H

#include <chrono>

#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>

/**
 * Sim Time Publisher Class publishes a simulated clock time based on real time and a multiplier to /clock
 */
class SimTimePublisher: public rclcpp::Node
{
public:
  /**
   * Sim Time Publisher Constructor
   */
  SimTimePublisher();

private:
  /**
   * Schedules how often we send message about simulated clock time
   */
  void timer_callback();

  /**
   * Callback for incoming clock messages to sync time
   *
   * @param msg Clock message
   */
  void in_clock_callback(const rosgraph_msgs::msg::Clock::SharedPtr msg);

  /**
   * Pointer for publishing to /clock topic
   */
  rclcpp::Publisher < rosgraph_msgs::msg::Clock > ::SharedPtr time_publisher_;

  /**
   * Pointer for subscribing to /clock topic
   */
  rclcpp::Subscription < rosgraph_msgs::msg::Clock > ::SharedPtr subscription_;

  /**
   * Pointer for timer
   */
  rclcpp::TimerBase::SharedPtr timer_;

  /**
   * Whether to use a clock multiplier
   */
  bool use_clock_multiplier_;

  /**
   * Clock multiplier value
   */
  double clock_multiplier_;

  /**
   * Reference time point to calculate elapsed time
   */
  std::chrono::time_point < std::chrono::steady_clock > reference_time_;

  /**
   * Last received clock time in seconds
   */
  double last_msg_time_;
};

#endif // SIM_TIME_PUBLISHER_H
