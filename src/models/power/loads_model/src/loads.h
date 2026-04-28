#ifndef LOADS_H
#define LOADS_H

#include <thread>
#include <memory>
#include <optional>
#include <string>
#include <chrono>
#include <set>
#include <functional>
#include <algorithm>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "test_load_node.h"
#include "solar.h"

#include "rclcpp/rclcpp.hpp"

/**
 * Load Publisher Class inherits from C++ ROS client library
 */
class LoadPublisher: public rclcpp::Node
{
public:
  /**
   * Load Publisher Constructor
   */
  LoadPublisher();

private:
  /**
   * Schedules how often we send message about total calculated power draw
   */
  void timer_callback();

  /**
   * Checks the rail control dictionary for rail states and sets loads draw to 0 if that particular rail is off
   */
  void CheckRails();

  /**
   * Summation of loads power draw on specific rails
   */
  void SummationOfPower();

  /**
   * Pointer for timer
   */
  rclcpp::TimerBase::SharedPtr timer_;

  /**
   * Pointer for publishing to topic
   */
  rclcpp::Publisher < sensor_msgs::msg::JointState > ::SharedPtr publisher_;

  /**
   * Pointer for publishing to topic power_draw_on_rails_w
   */
  rclcpp::Publisher < sensor_msgs::msg::JointState > ::SharedPtr power_draw_list_publisher_;

  /**
   * Pointer for subscribing to solar topic
   */
  rclcpp::Subscription < sensor_msgs::msg::JointState > ::SharedPtr solar_umbilical_power_sub_;

  /**
   * Pointer for subscribing to voltage rail controls
   */
  rclcpp::Subscription < sensor_msgs::msg::JointState > ::SharedPtr voltage_rail_control_sub;

  /**
   * Pointer for subscribing to fault controls
   */
  rclcpp::Subscription < sensor_msgs::msg::JointState > ::SharedPtr fault_control_sub;

  /**
   * Vector of loads on 12V rail
   */
  std::vector < std::string > loads_12V_;

  /**
   * Vector of loads on 5V rail
   */
  std::vector < std::string > loads_5V_;

  /**
   * Vector of loads on 3.3V rail
   */
  std::vector < std::string > loads_3_3V_;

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
   * Dictionary of voltage rail names and their on/off states, initially set to on for all rails
   */
  std::unordered_map < std::string, double > rail_control_dict_ = {
    {"Bus_Voltage", 1.0},
    {"28V_Rail", 1.0},
    {"12V_Rail", 1.0},
    {"5V_Rail", 1.0},
    {"3_3V_Rail", 1.0},
  };

  /**
   * Vector for subscriber objects of each electric load
   */
  std::vector < rclcpp::Subscription < sensor_msgs::msg::JointState > ::SharedPtr >
  load_subscriptions_;

  /**
   * Vector for given load objects
   */
  std::vector < std::string > normal_distribution_loads;

  /**
   * Vector for load topics given in launch file
   */
  std::vector < std::string > external_load_topics;

  /**
   * Vector of all load names
   */
  std::vector < std::string > load_names;

  /**
   * Vector of electric load topics
   */
  std::vector < std::string > load_topics;

  /**
   * Vector that stores load draws for each load
   */
  std::vector < double > load_draws_;

  /**
   * Variables for dynamic parameter names
   */
  std::string name = "";

  /**
   * Variables for dynamic parameter names
   */
  std::string external_name = "";

  /**
   * Variables to store load values
   */
  double total_load_ = 0.0;

  /**
   * Variables to store load values
   */
  double solar_umbilical_power_load_ = 0.0;

  /**
   * Variables to store load values
   */
  size_t loads_size = 0;

  /**
   * Boolean for using sim time
   */
  bool use_sim_time {false};

  /**
   * Subscribe to voltage rail control topic
   *
   * @param msg Voltage rail control emssage
   */
  void rail_control(const sensor_msgs::msg::JointState::SharedPtr msg);

  /**
   * Subscribe to fault control topic
   *
   * @param msg Fault control message
   */
  void fault_control(const sensor_msgs::msg::JointState::SharedPtr msg);

  /**
   * Subscribe to faults
   */
  rclcpp::Subscription < sensor_msgs::msg::JointState > ::SharedPtr fault_sub_;

  /**
   * Battery fault code is originally set to no fault
   */
  double battery_fault_code = 0.0;

  /**
   * Rail fault code is originally set to no fault
   */
  double rail_fault_code = 0.0;

  /**
   * Fault callback for subscribing to fault_status topic
   *
   * @param msg Fault status message
   */
  void fault_callback(const sensor_msgs::msg::JointState::SharedPtr msg);
};

#endif // LOADS_H
