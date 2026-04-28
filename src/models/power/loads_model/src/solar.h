#ifndef SOLAR_H
#define SOLAR_H

#include <thread>
#include <memory>
#include <optional>
#include <string>
#include <chrono>

#include <random>
#include <ctime>


#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <functional>
#include "test_load_node.h"

/**
 * Solar Panel Publisher Class inherits from C++ ROS client library
 */
class SolarPublisher: public rclcpp::Node
{
public:
  /**
   * Solar Publisher Constructor
   */
  SolarPublisher();

private:
  /**
   * Solar Panel Initializer Method which retrieves values for solar panel draw from launch file
   */
  void init();

  /**
   * Schedules how often we send message about total calculated power draw
   */
  void send_message();

  /**
   * Pointer for timer
   */
  rclcpp::TimerBase::SharedPtr timer_;

  /**
   * Pointer for publishing to solar topic
   */
  rclcpp::Publisher < sensor_msgs::msg::JointState > ::SharedPtr publisher_;

  /**
   * Calculates total solar panel power based on dust coverage and the sun angle
   * @return Total solar panel power
   */
  double generatePwrTotal();

  /**
   * Seed for random number generator
   */
  int seed = 0;

  /**
   *  Initializes left sun angle for solar panel calculations
   */
  double sun_angle_rad_left = 0.0;

  /**
   *  Initializes left dust coverage for solar panel calculations
   */
  double dust_coverage_left = 0.0;

  /**
   *  Initializes left max power for solar panel calculations
   */
  double max_power_left_w = 0.0;

  /**
   *  Initializes right sun angle for solar panel calculations
   */
  double sun_angle_rad_right = 0.0;

  /**
   *  Initializes right dust coverage for solar panel calculations
   */
  double dust_coverage_right = 0.0;

  /**
   *  Initializes right max power for solar panel calculations
   */
  double max_power_right_w = 0.0;

  /**
   *  Initializes umbilical power sun angle for solar panel calculations
   */
  double umbilical_power_sun_angle_rad = 0.0;

  /**
   *  Initializes umbilical power dust coverage for solar panel calculations
   */
  double umbilical_power_dust_coverage = 0.0;

  /**
   *  Initializes max power umbilical power connection for solar panel calculations
   */
  double max_power_umbilical_connection_w = 0.0;

  /**
   * Callback functions for subscriptions to left panel dust coverage
   *
   * @param msg Left dust message
   */
  void leftDustCallback(const sensor_msgs::msg::JointState::SharedPtr msg);

  /**
   * Callback functions for subscriptions to right panel dust coverage
   *
   * @param msg Right dust message
   */
  void rightDustCallback(const sensor_msgs::msg::JointState::SharedPtr msg);

  /**
   * Callback functions for subscriptions to umbilical power connection dust coverage
   *
   * @param msg Umbilical power dust message
   */
  void umbilicalPowerDustCallback(const sensor_msgs::msg::JointState::SharedPtr msg);

  /**
   * Callback functions for subscriptions to left panel sun angle
   *
   * @param msg Left sun angle message
   */
  void leftSunAngleCallback(const sensor_msgs::msg::JointState::SharedPtr msg);

  /**
   * Callback functions for subscriptions to right panel sun angle
   *
   * @param msg Right sun angle message
   */
  void rightSunAngleCallback(const sensor_msgs::msg::JointState::SharedPtr msg);

  /**
   * Callback functions for subscriptions to umbilical power connection sun angle
   *
   * @param msg Umbilical power sun angle message
   */
  void umbilicalPowerSunAngleCallback(const sensor_msgs::msg::JointState::SharedPtr msg);

  /**
   * Subscription pointers for dust coverage and sun angle topics
   */
  rclcpp::Subscription < sensor_msgs::msg::JointState > ::SharedPtr left_panel_dust_coverage_sub_;

  /**
   * Subscription pointers for dust coverage and sun angle topics
   */
  rclcpp::Subscription < sensor_msgs::msg::JointState > ::SharedPtr right_panel_dust_coverage_sub_;

  /**
   * Subscription pointers for dust coverage and sun angle topics
   */
  rclcpp::Subscription < sensor_msgs::msg::JointState >
  ::SharedPtr umbilical_power_dust_coverage_sub_;

  /**
   * Subscription pointers for dust coverage and sun angle topics
   */
  rclcpp::Subscription < sensor_msgs::msg::JointState > ::SharedPtr left_panel_sun_angle_norm_sub_;

  /**
   * Subscription pointers for dust coverage and sun angle topics
   */
  rclcpp::Subscription < sensor_msgs::msg::JointState > ::SharedPtr right_panel_sun_angle_norm_sub_;

  /**
   * Subscription pointers for dust coverage and sun angle topics
   */
  rclcpp::Subscription < sensor_msgs::msg::JointState >
  ::SharedPtr umbilical_power_sun_angle_norm_sub_;

  /**
   * Random number generator for any randomization needs
   */
  std::mt19937 rng_;

  /**
   * Boolean for using sim time
   */
  bool use_sim_time {false};
};


#endif // SOLAR_H
