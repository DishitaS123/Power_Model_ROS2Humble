#ifndef TEST_LOAD_NODE_H
#define TEST_LOAD_NODE_H

#include <thread>
#include <memory>
#include <optional>
#include <string>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <unordered_map>
#include <map>
#include <random>
#include <ctime>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

/**
 * Test Load Node Class inherits from C++ ROS client library
 */
/**
 * Test Load Node Class inherits from C++ ROS client library
 */
class TestLoadNode: public rclcpp::Node
{
public:
  /**
   * Data Publisher Node Constructor
   */
  TestLoadNode();

private:
  /**
   * Timer to publish values to specific topics
   */
  void timer_callback();

  /**
   * Creates random distribution of solar angle and dust coverage for both solar panels and umbilical power connection
   */
  void generateSolarUmbilicalPowerStats();

  /**
   * Publishes power to external topics for testing purposes
   */
  void generateExternalTopicsPower();

  /**
   * Calculates normal distribution
   * @param max_power Max power of electric load
   * @param nominal_power Nominal power of electric load
   * @param std_dev Standard deviation of electric load
   * @return Normal distribution value
   */
  double generateRandomPower(double max_power, double nominal_power, double std_dev);

  /**
   * Gets values from values vector for generateRandomPower function
   * @param i Index values of values array
   * @return Normal distribution value for a specific electric load
   */
  double powerDraw(size_t i);

  /**
   * Sets voltage rails to on/off and publishes message
   */
  void setPowerOutput();

  /**
   * Timer for publishing messages
   */
  rclcpp::TimerBase::SharedPtr timer_;

  /**
   * Pointer for publishing to /voltage_rails_on_off_control topic
   */
  //rclcpp::Publisher < sensor_msgs::msg::JointState > ::SharedPtr controls_publisher_;

  /**
   * Map of pointers to publisher objects for each load
   */
  std::unordered_map < std::string,
  rclcpp::Publisher < sensor_msgs::msg::JointState > ::SharedPtr > load_pub_map_;

  /**
   * Publishers for solar stats
   */
  rclcpp::Publisher < sensor_msgs::msg::JointState > ::SharedPtr solar_left_dust_pub_;

  /**
   * Publishers for solar stats
   */
  rclcpp::Publisher < sensor_msgs::msg::JointState > ::SharedPtr solar_right_dust_pub_;

  /**
   * Publishers for umbilical connection power
   */
  rclcpp::Publisher < sensor_msgs::msg::JointState > ::SharedPtr umbilical_power_dust_pub_;

  /**
   * Publishers for solar stats
   */
  rclcpp::Publisher < sensor_msgs::msg::JointState > ::SharedPtr left_panel_sun_angle_normal_pub_;

  /**
   * Publishers for solar stats
   */
  rclcpp::Publisher < sensor_msgs::msg::JointState > ::SharedPtr right_panel_sun_angle_normal_pub_;

  /**
   * Publishers for umbilical connection power
   */
  rclcpp::Publisher < sensor_msgs::msg::JointState >
  ::SharedPtr umbilical_power_sun_angle_normal_pub_;

  /**
   * Vector of electric load topics
   */
  std::vector < std::string > load_topics;

  /**
   * Vector for load topics given in launch file
   */
  std::vector < std::string > external_load_topics;

  /**
   * Vector for publisher objects of each external electric load
   */
  std::vector < rclcpp::Publisher < sensor_msgs::msg::JointState > ::SharedPtr >
  load_publishers_;

  /**
   * Vector of arrays that stores max, nominal, and std dev power for each electric load
   */
  std::vector < std::array < double, 3 >> values;

  /**
   * Map to get publish names for each electric load
   */
  std::unordered_map < std::string, std::string > name_to_publish;

  /**
   * Variable for topic name
   */
  std::string topic_name = "";

  /**
   * Variable for external topic name
   */
  std::string external_topic_name = "";

  /**
   * Variables for publishing name
   */
  std::string publishing_name = "";

  /**
   * Variables for max power name
   */
  std::string max_w_name = "";

  /**
   * Variables for nominal power name
   */
  std::string nominal_w_name = "";

  /**
   * Variables for standard deviation power name
   */
  std::string std_dev_w_name = "";

  /**
   * Variables for name
   */
  std::string name = "";

  /**
   * Variables for publish name
   */
  std::string publish_name = "";

  /**
   * Variables for load topic name
   */
  std::string load_topic_name = "";

  /**
   * Variable for storing number generated from normal distribution
   */
  double x;

  /**
   * Variable for seed for testing
   */
  int seed = 0;

  /**
   * Variable for max power value
   */
  double max_w = 0.0;

  /**
   * Variable for nominal power value
   */
  double nominal_w = 0.0;

  /**
   * Variable for standard deviation value
   */
  double std_dev_w = 0.0;

  /**
   * Variable for max random power
   */
  double max_w_for_random_pwr = 0.0;

  /**
   * Variable for nominal random power
   */
  double nominal_w_for_random_pwr = 0.0;

  /**
   * Variable for standard deviation random power
   */
  double std_dev_w_for_random_pwr = 0.0;

  /**
   * Variable for power draw
   */
  double power_draw_ = 0.0;

  /**
   * Variable for publishing power draw
   */
  double publish_power_draw_ = 0.0;

  /**
   * Counter variable
   */
  int num = 0;

  /**
   * Random variable that helps simulate random data within the given distributions
   */
  std::mt19937 rng_;

  /**
   * Boolean for using sim time
   */
  bool use_sim_time {false};
};

#endif // TEST_LOAD_NODE_H
