#include "test_load_node.h"
#include <rclcpp/create_timer.hpp>

using namespace std::chrono_literals;
using std::placeholders::_1;

TestLoadNode::TestLoadNode()
: Node("test_load_node")
{
  // gathers all loads from launch file
  this->seed = this->declare_parameter<int>("seed", 0);
  rng_.seed(this->seed);

  this->declare_parameter("normal_distribution_loads", std::vector<std::string>{});
  this->load_topics = this->get_parameter("normal_distribution_loads").as_string_array();

  this->declare_parameter("external_loads_topics_list", std::vector<std::string>{});
  this->external_load_topics = this->get_parameter("external_loads_topics_list").as_string_array();

  for (size_t i = 0; i < load_topics.size(); i++) {
    topic_name = load_topics[i];
    publishing_name = "total_" + load_topics[i] + "_power_draw";

    max_w_name = topic_name + "_max_w";
    nominal_w_name = topic_name + "_nominal_w";
    std_dev_w_name = topic_name + "_std_dev_w";

    // declares and gets parameters for each electric load
    this->max_w = this->declare_parameter<double>(max_w_name, 0.0);
    this->nominal_w = this->declare_parameter<double>(nominal_w_name, 0.0);
    this->std_dev_w = this->declare_parameter<double>(std_dev_w_name, 0.0);

    // stores load values in a vector of arrays called values
    values.push_back({max_w, nominal_w, std_dev_w});

    name = "electric_load_w_" + load_topics[i] + "_w";

    // creates dynamic publisher for each load and topic
    load_pub_map_[load_topics[i]] = this->create_publisher<sensor_msgs::msg::JointState>(name, 10);

    // adds load name to name to publish map for easy retrieval later
    name_to_publish[topic_name] = publishing_name;
  }

  this->get_parameter("use_sim_time", use_sim_time);

  if (use_sim_time) {
    RCLCPP_INFO(this->get_logger(), "Using simulated time for test load node");

    // Create timer using the node's clock (respects use_sim_time parameter)
    this->timer_ = rclcpp::create_timer(
      this,
      // from rclcpp::Node
      this->get_clock(),
      rclcpp::Duration::from_seconds(1.0),
      std::bind(&TestLoadNode::timer_callback, this));
  } else {
    RCLCPP_INFO(this->get_logger(), "Using system time for test load node");
    timer_ = this->create_wall_timer(
      // sets timer for frequency of publishing messages
      1000ms, // publish every (1 second)
      std::bind(&TestLoadNode::timer_callback, this));
  }
}

void TestLoadNode::timer_callback()
{
  // creates dummy values for control topic
  // this->setPowerOutput();

  this->generateSolarUmbilicalPowerStats();

  for (size_t i = 0; i < load_topics.size(); i++) {
    // create message of type joint state
    auto message = sensor_msgs::msg::JointState();

    load_topic_name = load_topics[i];

    // finds publish name in map and gets index value to retrieve correct load stats from the values vector
    auto finder = name_to_publish.find(load_topic_name);
    if (finder != name_to_publish.end()) {
      this->num = i;
      this->publish_name = finder->second;
    }

    // generates normal distribution
    this->publish_power_draw_ = powerDraw(num);
    // publishes values to specific topic
    message.name.push_back(publish_name);
    message.position.push_back(this->publish_power_draw_);

    RCLCPP_INFO(this->get_logger(), "%s: %.2f", this->publish_name.c_str(), this->power_draw_);
    load_pub_map_[this->load_topic_name]->publish(message);
  }

  // used for simulating power to external topics for testing reasons
  // this->generateExternalTopicsPower();
}

void TestLoadNode::generateSolarUmbilicalPowerStats()
{
  // creates publishers for the dust coverage and solar angles
  solar_left_dust_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
    "left_panel_dust_coverage", 10);
  solar_right_dust_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
    "right_panel_dust_coverage", 10);
  left_panel_sun_angle_normal_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
    "left_panel_sun_angle_rad", 10);
  right_panel_sun_angle_normal_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
    "right_panel_sun_angle_rad", 10);

  // creates publishers for the dust coverage and solar angles of umbilical connection power
  umbilical_power_dust_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
    "umbilical_power_dust_coverage", 10);
  umbilical_power_sun_angle_normal_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
    "umbilical_power_sun_angle_rad", 10);
}

void TestLoadNode::generateExternalTopicsPower()
{
  load_publishers_.resize(this->external_load_topics.size());

  for (size_t i = 0; i < external_load_topics.size(); i++) {
    external_topic_name = external_load_topics[i];

    // create publisher object for each external load and listens for value
    load_publishers_[i] = this->create_publisher<sensor_msgs::msg::JointState>(
      external_topic_name, 10);

    auto external_topic_message = sensor_msgs::msg::JointState();
    external_topic_message.name.push_back(external_topic_name);
    external_topic_message.position.push_back(10.0);

    RCLCPP_INFO(this->get_logger(), "%s: %.2f", this->external_topic_name.c_str(), 10.0);
    load_publishers_[i]->publish(external_topic_message);
  }
}

double TestLoadNode::generateRandomPower(double max_power, double nominal_power, double std_dev)
{
  std::normal_distribution<double> dist(nominal_power, std_dev);
  do {
    x = dist(rng_);
  } while (x > max_power || x < 0.0);
  return x;
}

double TestLoadNode::powerDraw(size_t i)
{
  max_w_for_random_pwr = values[i][0];
  nominal_w_for_random_pwr = values[i][1];
  std_dev_w_for_random_pwr = values[i][2];
  power_draw_ = this->generateRandomPower(
    this->max_w_for_random_pwr,
    this->nominal_w_for_random_pwr,
    this->std_dev_w_for_random_pwr);
  return this->power_draw_;
}

// sets dummy values for testing the control topic
// void TestLoadNode::setPowerOutput()
// {
// controls are published to topic
//   this->controls_publisher_ = this->create_publisher<sensor_msgs::msg::JointState>(
//     "voltage_rails_on_off_control", 10);

//   auto voltage_rail_message = sensor_msgs::msg::JointState();

//   // if list of values are already given, sets the name and position as indicated
//   voltage_rail_message.name = {"12V_RAIL_1", "3_3V_CH1", "5V_CH1"};
//   voltage_rail_message.position = {0.0, 1.0, 0.0};

//   controls_publisher_->publish(voltage_rail_message);
// }
