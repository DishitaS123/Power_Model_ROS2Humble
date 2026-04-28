#ifndef FAULTS_H
#define FAULTS_H

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include <map>
#include <vector>
#include <string>
#include <cmath>
#include <algorithm>


class FaultsNode: public rclcpp::Node
{
public:
/**
 * @brief Constructor for FaultsNode
 * Initializes the ROS node, publisher, and subscriber
 */
  FaultsNode();

private:
  /**
   * @brief Callback function for battery remaining capacity subscription
   *
   * @param msg Battery capacity in Joules
   */
  void battery_callback(const sensor_msgs::msg::JointState::SharedPtr msg);

  /**
   * @brief Timer callback function to publish fault status periodically
   */
  void timer_callback();

  /**
   * @brief Timer callback function to publish fault status periodically
   *
   * @param msg Power rail distribution with voltage (V) and current (Amps) values
   */
  void rail_callback(const sensor_msgs::msg::JointState::SharedPtr msg);

  /**
   * @brief Timer callback function to publish fault status periodically
   *
   * @param msg Fault status message
   */
  void fault_callback(const sensor_msgs::msg::JointState::SharedPtr msg);

  /**
   * @brief Injects fault from command line
   *
   * @param msg Fault message from user injecting faults from command line
   */
  void fault_injection(const sensor_msgs::msg::JointState::SharedPtr msg);

  /**
   * @brief Publisher for fault status messages
   *
   */
  rclcpp::Publisher < sensor_msgs::msg::JointState > ::SharedPtr fault_publisher_;

  /**
   * @brief Publisher for to turn on or off rails
   */
  rclcpp::Publisher < sensor_msgs::msg::JointState > ::SharedPtr voltage_rail_control_publisher_;

  /**
   * @brief Subscriber for remaining battery capacity messages
   *
   */
  rclcpp::Subscription < sensor_msgs::msg::JointState > ::SharedPtr battery_subscriber_;

  /**
   * @brief Subscriber for rail voltage/current
   *
   */
  rclcpp::Subscription < sensor_msgs::msg::JointState > ::SharedPtr rail_subscriber_;

  /**
   * @brief Subscriber for fault status
   *
   */
  rclcpp::Subscription < sensor_msgs::msg::JointState > ::SharedPtr fault_subscriber_;

  /**
   * @brief Subscriber for fault value (fault injection topic)
   *
   */
  rclcpp::Subscription < sensor_msgs::msg::JointState > ::SharedPtr fault_value_subscriber_;

  /**
   * @brief Timer for periodic fault status publishing
   *
   */
  rclcpp::TimerBase::SharedPtr timer_;

  /**
   * @brief Remaining battery capacity in Joules
   *
   */
  double remaining_battery_J;

  /**
   * @brief Battery fault
   *
   */
  std::vector < double > battery_fault = {0.0, 0.0, 0.0, 0.0};

  /**
   * @brief Volt fault
   *
   */
  std::vector < double > volt_fault = {0.0, 0.0, 0.0, 0.0};

  /**
   * @brief Current fault
   *
   */
  std::vector < double > current_fault = {0.0, 0.0, 0.0, 0.0};

  /**
   * @brief Battery threshold in Joules
   *
   */
  double battery_threshold_J;

  /**
   * @brief Battery capacity in Joules
   *
   */
  double capacity_J {0.0};

  /**
   * @brief Battery threshold Percentage
   *
   */
  static constexpr double BATTERY_THRESHOLD_PERCENT = 15.0;

  /**
   * @brief Rail configs
   *
   */
  std::map < std::string, double > rail_expected;

  /**
   * @brief Rail configs
   *
   */
  std::map < std::string, double > rail_curr_lims;

  /**
   * @brief Rail configs
   *
   */
  std::vector < std::string > rail_order;

  /**
   * @brief Rail fault code
   *
   */
  int rail_fault_code_ {0};

  /**
   * @brief Fault Code Values for no fault
   *
   */
  static constexpr double FAULT_RAIL_OK = 0.0;

  /**
   * @brief Fault Code Values for under voltage fault
   *
   */
  static constexpr double FAULT_RAIL_UNDER_VOLT = 1.0;

  /**
   * @brief Fault Code Values for over voltage fault
   *
   */
  static constexpr double FAULT_RAIL_OVER_VOLT = 2.0;

  /**
   * @brief Fault Code Values for over current fault
   *
   */
  static constexpr double FAULT_RAIL_OVER_CURRENT = 3.0;

  /**
   * @brief Fault Code Values for under current fault
   *
   */
  static constexpr double FAULT_RAIL_UNDER_CURRENT = 4.0;

  /**
   * @brief Fault Code Values for no fault in battery
   *
   */
  static constexpr double FAULT_NONE = 5.0;

  /**
   * @brief Fault Code Values for battery depleted fault
   *
   */
  static constexpr double FAULT_BATTERY_DEPLETED = 6.0;

  /**
   * @brief Callbacks to ensure rails that are off are not fautl checked
   *
   */
  rclcpp::Subscription < sensor_msgs::msg::JointState > ::SharedPtr rail_state_subscriber_;

  /**
   * @brief Vector of rail state names
   *
   */
  std::vector < std::string > rail_state_names_;

  /**
   * @brief Vector of rail states on or off
   *
   */
  std::vector < double > rail_state_on_off_;

  /**
   * @brief Initializer for value
   *
   */
  double value = 0.0;

  /**
   * @brief Vector of rail names
   *
   */
  std::vector < std::string >
  control_names = {"Bus_Voltage", "28V_Rail", "12V_Rail", "5V_Rail", "3_3V_Rail"};

  /**
   * @brief Enum for rail name
   *
   */
  enum class RailType
  {
    BusVoltage,
    Rail12V,
    Rail5V,
    Rail3_3V,
    Unknown
  };

  /**
   * @brief Enum to convert rail name to index value
   *
   */
  RailType stringToRailType(const std::string & name)
  {
    if (name == "Bus_Voltage") {return RailType::BusVoltage;}
    if (name == "12V_Rail") {return RailType::Rail12V;}
    if (name == "5V_Rail") {return RailType::Rail5V;}
    if (name == "3_3V_Rail") {return RailType::Rail3_3V;}
    return RailType::Unknown;
  }

  /**
   * @brief Enum for fault name
   *
   */
  enum class FaultType
  {
    BusVoltage,
    Rail12V,
    Rail5V,
    Rail3_3V,
    Unknown
  };

  /**
   * @brief Rail states initialized to 1.0
   *
   */
  std::vector < double > current_rail_states_ = {1.0, 1.0, 1.0, 1.0, 1.0};

};

#endif // FAULTS_H
