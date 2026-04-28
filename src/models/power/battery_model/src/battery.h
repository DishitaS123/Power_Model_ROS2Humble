#ifndef BATTERY_H
#define BATTERY_H

#include <memory>
#include <string>
#include <chrono>
#include <thread>
#include <optional>
#include <functional>
#include <ctime>
#include <algorithm>
#include <cmath>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>

#include <sensor_msgs/msg/joint_state.hpp>

#include "battery_helper.h"

/**
 * @class BatteryNode
 *
 * @brief ROS2 node that simulates a battery by integrating power draw over time using the midpoint rule.
 */
class BatteryNode: public rclcpp::Node {
public:
  BatteryNode();

  /**
   * @brief Sets the battery capacity in Joules
   *
   * @param capacity Battery capacity in Joules
   */
  void set_capacity(double capacity) {this->capacity_J = capacity;}

  /**
   * @brief Sets the remaining battery capacity in Joules
   *
   * @param remaining Remaining capacity in Joules
   */
  void set_remaining(double remaining) {this->new_remaining_J = remaining;}

  /**
   * @brief Gets the battery capacity in Joules
   *
   * @return Battery capacity in Joules
   */
  double get_capacity() const {return this->capacity_J;}

  /**
   * @brief Gets the remaining battery capacity in Joules
   *
   * @return Remaining capacity in Joules
   */
  double get_remaining() const {return this->new_remaining_J;}

  /**
   * @brief Interpolates cell voltage based on state of charge (SOC), uses piecewise linear approximation
   * uses member variables remaining_J and capacity_J to calculate SOC
   *
   * @return Interpolated cell voltage in Volts
   */
  double interpolate_cell_voltage();

  /**
   * @brief Calculates bus voltage based off battery voltage, battery resistance, and total power draw
   *
   * @param Vbatt Battery voltage (Volts)
   * @param Rbatt Resistance of battery (Ohms)
   * @param PowerDrawCallBack Power draw retrieved from subscribing to message (Watts)
   *
   * @return Bus voltage in Volts
   */
  double bus_voltage_calculation(double Vbatt, double Rbatt, double PowerDrawCallBack);

private:
  /**
   * Electrical default parameters
   * @brief Callback function to handle incoming power draw messages by using either midpoint or trapezoidal to update the energy used
   *
   * @param msg Shared pointer to the JointState message containing power draw data
   */
  void powerDrawMsg(const sensor_msgs::msg::JointState::SharedPtr msg);

  /**
   * @brief Performs trapezoidal integration to update battery state and publish remaining capacity
   *
   */
  void timer_callback();

  /**
   * @brief Subscriber for power draw topic
   */
  rclcpp::Subscription < sensor_msgs::msg::JointState > ::SharedPtr pwr_draw_subscriber;

  /**
   * @brief Publisher for remaining capacity topic
   */
  rclcpp::Publisher < sensor_msgs::msg::JointState > ::SharedPtr publisher_;

  /**
   * @brief Publisher for battery voltages and current topic
   */
  rclcpp::Publisher < sensor_msgs::msg::JointState > ::SharedPtr voltage_current_publisher;

  /**
   * @brief Battery capacity in Joules
   */
  double capacity_J = 0.0;

  /**
   * @brief Flag to indicate if previous values are initialized
   */
  bool have_prev {false};

  /**
   * @brief Previous power draw in Watts
   */
  double p_prev_W = 0.0;

  /**
   * @brief Previous time stamp
   */
  rclcpp::Time t_prev {0, 0, RCL_ROS_TIME};

  /**
   * @brief Total energy used in Joules
   */
  double energy_used_J = 0.0;

  /**
   * @brief Integration type is set to trapezoidal
   */
  std::string integration_type = "";

  /**
   * @brief Latest power draw callback value in Watts
   */
  double powerDrawWCallback = 0.0;

  /**
   * @brief Timer for updates (calls callback functions)
   */
  rclcpp::TimerBase::SharedPtr timer_;

  /**
   * @brief New calculated remaining capacity in Joules
   */
  double new_remaining_J = 0.0;

  /**  * @brief Use simulation time
   *
   */
  bool use_sim_time {false};
  /**
   * @brief Variable for battery voltage
   */
  double vbatt = 0.0;

  /**
   * @brief Variable for bus voltage
   */
  double vbus = 0.0;

  /**
   * @brief Variable for battery resistance
   */
  double rbatt = 0.0;

  /**
   * @brief Variable for battery current in Amps
   */
  double ibatt_amps = 0.0;

  /**
   * @brief Pointer for publishing to topic power_rail_distribution_v_a
   */
  rclcpp::Publisher < sensor_msgs::msg::JointState > ::SharedPtr power_rail_publisher_;

  /**
   * @brief Pointer for publishing to topic bus_voltage_v
   */
  rclcpp::Publisher < sensor_msgs::msg::JointState > ::SharedPtr bus_voltage_publisher_;

  /**
   * @brief Power rail timer
   */
  rclcpp::TimerBase::SharedPtr power_rail_timer_;

  /**
   * @brief Publishing power rail distribution function
   */
  void publish_power_rail_distribution();

  /**
   * @brief Voltage and current of each rail
   */
  std::pair < double, double > get_rail_voltage_current(const std::string & rail_name);
};

#endif  // BATTERY_H
