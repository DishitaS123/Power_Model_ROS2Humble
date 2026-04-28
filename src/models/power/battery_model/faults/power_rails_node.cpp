#include <chrono>
#include <functional>
#include <algorithm>

#include "power_rails_node.h"

using namespace std::chrono_literals;
using std::placeholders::_1;

PowerRailsNode::PowerRailsNode()
: Node("power_rails_node")
{
  this->battery_voltage_sub = this->create_subscription<sensor_msgs::msg::JointState>(
    "bus_voltage_v", 10,
    std::bind(&PowerRailsNode::battery_callback, this, _1));

  // SetPowerOutput - sub control topic
  this->control_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
    "/voltage_rails_on_off_control", 10,
    std::bind(&PowerRailsNode::control_callback, this, _1));

  this->feedback_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
    "/voltage_rails_on_off_feedback", 10,
    std::bind(&PowerRailsNode::feedback_callback, this, _1));

  // Subscriber for voltage rails powers
  this->power_rail_sub = this->create_subscription<sensor_msgs::msg::JointState>(
    "power_draw_on_rails_w", 10,
    std::bind(&PowerRailsNode::power_rail_callback, this, _1));

  // GetPowerOutput - feedback topic
  this->feedback_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
    "/voltage_rails_on_off_feedback",
    10);

  this->distribution_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
    "/power_rail_distribution_v_a",
    10);

  distribution_timer_ = this->create_wall_timer(
    1000ms,
    std::bind(&PowerRailsNode::distribution_timer_callback, this));
}

void PowerRailsNode::control_callback(
  const sensor_msgs::msg::JointState::SharedPtr msg)
{
  this->feedback_pub_->publish(*msg);
}

void PowerRailsNode::feedback_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  //pass through loads
  if (msg->position.size() == 5) {
    //bus voltage
    this->rail_on_off_[0] = msg->position[0];
    //28V
    this->rail_on_off_[1] = msg->position[1];
    //12V
    this->rail_on_off_[2] = msg->position[2];
    //5V
    this->rail_on_off_[3] = msg->position[3];
    //3.3V
    this->rail_on_off_[4] = msg->position[4];
    RCLCPP_INFO(
      this->get_logger(), "Feedback received: rail states updated [%.1f, %.1f, %.1f, %.1f, %.1f]",
      this->rail_on_off_[0], this->rail_on_off_[1], this->rail_on_off_[2], this->rail_on_off_[3],
      this->rail_on_off_[4]);
  } else {
    // Reset to sensible defaults when message empty
    RCLCPP_ERROR(
      this->get_logger(), "Feedback message has wrong size: %zu (expected 5). Positions received: %zu",
      msg->position.size(), msg->position.size());
    this->rail_on_off_[0] = 0.0;
    this->rail_on_off_[1] = 0.0;
    this->rail_on_off_[2] = 0.0;
    this->rail_on_off_[3] = 0.0;
    this->rail_on_off_[4] = 0.0;

    RCLCPP_ERROR(this->get_logger(), "Message is empty.");
  }
}

void PowerRailsNode::power_rail_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  //pass through loads
  if (msg->position.size() == 4) {
    this->power_draw_on_rails_dict_["28V_Rail"] = msg->position[0];
    this->power_draw_on_rails_dict_["12V_Rail"] = msg->position[1];
    this->power_draw_on_rails_dict_["5V_Rail"] = msg->position[2];
    this->power_draw_on_rails_dict_["3_3V_Rail"] = msg->position[3];
  } else {
    // Reset to sensible defaults when message empty
    this->power_draw_on_rails_dict_["28V_Rail"] = 0.0;
    this->power_draw_on_rails_dict_["12V_Rail"] = 0.0;
    this->power_draw_on_rails_dict_["5V_Rail"] = 0.0;
    this->power_draw_on_rails_dict_["3_3V_Rail"] = 0.0;

    RCLCPP_ERROR(this->get_logger(), "Power rail Message is empty.");
  }
}

void PowerRailsNode::battery_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  if (!msg->position.empty()) {
    this->battery_bus_voltage_ = msg->position[0];

    if ((!msg->velocity.empty())) {
      this->battery_bus_current_ = msg->velocity[0];
    } else {
      RCLCPP_ERROR(this->get_logger(), "Message does not contain ibatt fault code.");
    }
  } else {
    // Reset to sensible defaults when message empty
    this->battery_bus_voltage_ = 0.0;
    this->battery_bus_current_ = 0.0;

    RCLCPP_ERROR(this->get_logger(), "Message is empty.");
  }
}

void PowerRailsNode::update_rail_voltages_and_currents()
{
  RCLCPP_INFO(
    this->get_logger(), "voltage: %.2f V, current: %.2f A, size: %.ld",
    this->battery_bus_voltage_, this->battery_bus_current_, rail_on_off_.size()); // size is four

  for (size_t i = 0; i < rail_names_.size(); ++i) {
    if (rail_on_off_[i] > 0.5) {
      if (rail_names_[i] == "Bus_Voltage") {
        rail_voltage_[i] = this->battery_bus_voltage_;
        rail_current_[i] = this->battery_bus_current_;
      } else if (rail_names_[i] == "28V_Rail") {
        rail_voltage_[i] = 28.0;
        rail_current_[i] = this->power_draw_on_rails_dict_["28V_Rail"] / 28.0; //P/V = I
        RCLCPP_INFO(
          this->get_logger(), "REM: POWER draw on 28V: %.2f",
          this->power_draw_on_rails_dict_["28V_Rail"]);
      } else if (rail_names_[i] == "12V_Rail") {
        rail_voltage_[i] = 12.0;
        rail_current_[i] = this->power_draw_on_rails_dict_["12V_Rail"] / 12.0; //P/V = I
      } else if (rail_names_[i] == "5V_Rail") {
        rail_voltage_[i] = 5.0;
        RCLCPP_INFO(
          this->get_logger(), "REM: POWER draw on 5V: %.2f",
          this->power_draw_on_rails_dict_["5V_Rail"]);
        rail_current_[i] = this->power_draw_on_rails_dict_["5V_Rail"] / 5.0; //P/V = I
      } else if (rail_names_[i] == "3_3V_Rail") {
        rail_voltage_[i] = 3.3;
        RCLCPP_INFO(
          this->get_logger(), "REM: POWER draw on 3.3V: %.2f",
          this->power_draw_on_rails_dict_["3_3V_Rail"]);
        rail_current_[i] = this->power_draw_on_rails_dict_["3_3V_Rail"] / 3.3; // P/V = I
      } else {
        rail_voltage_[i] = 0.0;
        rail_current_[i] = 0.0;
      }
    } else {
      rail_voltage_[i] = 0.0;
      rail_current_[i] = 0.0;
    }
  }
}

void PowerRailsNode::distribution_timer_callback()
{
  update_rail_voltages_and_currents();

  sensor_msgs::msg::JointState msg;
  msg.name = this->rail_names_;
  msg.position = this->rail_voltage_;
  msg.velocity = this->rail_current_;

  distribution_pub_->publish(msg);
}
