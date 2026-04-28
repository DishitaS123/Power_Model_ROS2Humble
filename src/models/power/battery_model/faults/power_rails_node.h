#ifndef POWER_RAILS_NODE_H
#define POWER_RAILS_NODE_H

#include <vector>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

/**
 * Power Rails Node Class inherits from C++ ROS client library
 */
class PowerRailsNode: public rclcpp::Node
{
public:
  /**
   * Power Rails Constructor
   */
  PowerRailsNode();

private:
  /**
   * Dictionary for power draw on each rail
   */
  std::unordered_map < std::string, double > power_draw_on_rails_dict_ = {
    {"28V_Rail", 0.0},
    {"12V_Rail", 0.0},
    {"5V_Rail", 0.0},
    {"3_3V_Rail", 0.0},
  };

  /**
   * Callback for publishing message
   */
  void distribution_timer_callback();

  /**
   * Updates rail voltages and currents based off conditions
   */
  void update_rail_voltages_and_currents();

  /**
   * Power Rail Callback from power_draw_on_rails_w
   *
   * @param msg Power rail distribution with voltage (V) and current (Amps) values
   */
  void power_rail_callback(const sensor_msgs::msg::JointState::SharedPtr msg);

  /**
   * Battery Callback for bus voltage value
   *
   * @param msg Bus voltage message
   */
  void battery_callback(const sensor_msgs::msg::JointState::SharedPtr msg);

  /**
   * Callback to listen to voltage_rails_on_off_feedback
   *
   * @param msg Voltage rail control coming in from feedback message
   */
  void feedback_callback(const sensor_msgs::msg::JointState::SharedPtr msg);

  /**
   * Callback to listen to voltage_rails_on_off_control
   *
   * @param msg Voltage rail control coming in from control message
   */
  void control_callback(const sensor_msgs::msg::JointState::SharedPtr msg);

  /**
   * Pointer for publishing to topic voltage_rails_on_off_feedback
   */
  rclcpp::Publisher < sensor_msgs::msg::JointState > ::SharedPtr feedback_pub_;

  /**
   * Pointer for publishing to topic power_rail_distribution_v_a
   */
  rclcpp::Publisher < sensor_msgs::msg::JointState > ::SharedPtr distribution_pub_;

  /**
   * Pointer for subscribing to topic voltage_rails_on_off_control
   */
  rclcpp::Subscription < sensor_msgs::msg::JointState > ::SharedPtr control_sub_;

  /**
   * Pointer for subscribing to topic voltage_rails_on_off_feedback
   */
  rclcpp::Subscription < sensor_msgs::msg::JointState > ::SharedPtr feedback_sub_;

  /**
   * Pointer for subscribing to topic power_rail_distribution_v_a
   */
  rclcpp::Subscription < sensor_msgs::msg::JointState > ::SharedPtr power_rail_sub;

  /**
   * Pointer for subscribing to topic bus_voltage_v
   */
  rclcpp::Subscription < sensor_msgs::msg::JointState > ::SharedPtr battery_voltage_sub;

  /**
   * Distribution timer
   */
  rclcpp::TimerBase::SharedPtr distribution_timer_;

  /**
   * Vector of rail names
   */
  std::vector < std::string >
  rail_names_ = {"Bus_Voltage", "28V_Rail", "12V_Rail", "5V_Rail", "3_3V_Rail"};

  /**
   * Sets all rails to on initially
   */
  std::vector < double > rail_on_off_ = {1.0, 1.0, 1.0, 1.0, 1.0};

  /**
   * Sets all rail voltages to 1.0
   */
  std::vector < double > rail_voltage_ = {1.0, 1.0, 1.0, 1.0, 1.0};

  /**
   * Sets all rail currents to 1.0
   */
  std::vector < double > rail_current_ = {1.0, 1.0, 1.0, 1.0, 1.0};

  /**
   * Variable for bus voltage
   */
  double battery_bus_voltage_;

  /**
   * Variable for bus current
   */
  double battery_bus_current_;
};

#endif // POWER_RAILS_NODE_H
