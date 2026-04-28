#include "faults.h"

using namespace std::chrono_literals;
using std::placeholders::_1;
#include <functional>
#include <chrono>

FaultsNode::FaultsNode()
: Node("faults_node"),
  remaining_battery_J(0.0)
{
  // fault publisher -> publishes the fault codes (nobody subscribing yet)
  this->fault_publisher_ = this->create_publisher<sensor_msgs::msg::JointState>("fault_status", 10);

  this->voltage_rail_control_publisher_ = this->create_publisher<sensor_msgs::msg::JointState>(
    "voltage_rails_on_off_control", 10);

  // subscribe to battery remaining capacity
  battery_subscriber_ = this->create_subscription<sensor_msgs::msg::JointState>(
    "remaining_capacity_J",
    10,
    std::bind(&FaultsNode::battery_callback, this, _1));

  rail_subscriber_ = this->create_subscription<sensor_msgs::msg::JointState>(
    "/power_rail_distribution_v_a",
    10,
    std::bind(&FaultsNode::rail_callback, this, _1));

  fault_value_subscriber_ = this->create_subscription<sensor_msgs::msg::JointState>(
    "fault_value",
    10,
    std::bind(&FaultsNode::fault_injection, this, _1));

  fault_subscriber_ = this->create_subscription<sensor_msgs::msg::JointState>(
    "fault_status",
    10,
    std::bind(&FaultsNode::fault_callback, this, _1));

  this->declare_parameter<double>("battery_capacity_J", capacity_J);
  this->get_parameter("battery_capacity_J", capacity_J);

  battery_threshold_J = (BATTERY_THRESHOLD_PERCENT / 100.0) * capacity_J;

  timer_ = this->create_wall_timer(
    1000ms,
    std::bind(&FaultsNode::timer_callback, this));
}

// fault battery depleted (battery in flames)
void FaultsNode::battery_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  remaining_battery_J = msg->position[0];

  // check the remaining capacity of the battery and set fault code to 5 if = 0 -> ESTABLISH THRESHOLD LATER
  if (remaining_battery_J <= battery_threshold_J) {
    if (battery_fault[0] != FAULT_BATTERY_DEPLETED) {
      battery_fault =
      {FAULT_BATTERY_DEPLETED, FAULT_BATTERY_DEPLETED, FAULT_BATTERY_DEPLETED,
        FAULT_BATTERY_DEPLETED};
      RCLCPP_WARN(this->get_logger(), "Battery depleted. Remaining: %.2f J", remaining_battery_J);

      auto message = sensor_msgs::msg::JointState();
      message.name = {"Bus_Voltage", "28V_RAIL", "12V_RAIL", "5V_RAIL", "3_3V_RAIL"};
      message.position = {0.0, 0.0, 0.0, 0.0, 0.0};
      this->voltage_rail_control_publisher_->publish(message);
    }
  } else {
    if (battery_fault[0] == FAULT_BATTERY_DEPLETED) {
      battery_fault = {FAULT_NONE, FAULT_NONE, FAULT_NONE, FAULT_NONE};
      RCLCPP_INFO(
        this->get_logger(), "Battery fault cleared. Remaining: %.2f J", remaining_battery_J);

      auto message = sensor_msgs::msg::JointState();
      message.name = {"Bus_Voltage", "28V_RAIL", "12V_RAIL", "5V_RAIL", "3_3V_RAIL"};
      message.position = {1.0, 1.0, 1.0, 1.0, 1.0};
      this->voltage_rail_control_publisher_->publish(message);
    }
  }
}

// voltage is over fault, too much current is being drawn fault
void FaultsNode::rail_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  if (msg->name.size() == msg->position.size()) {
    for (size_t a = 0; a < msg->name.size(); a++) {
      if (msg->name[a] == "Bus_Voltage") {
        if ((msg->position[a]) < (16.0 * 0.9)) {
          volt_fault.push_back(FAULT_RAIL_UNDER_VOLT);
          RCLCPP_WARN(
            this->get_logger(),
            "FAULT: FAULT_RAIL_UNDER_VOLT on Bus Voltage");
        } else if ((msg->position[a]) > (16.0 * 1.1)) {
          volt_fault.push_back(FAULT_RAIL_UNDER_VOLT);
          RCLCPP_WARN(
            this->get_logger(),
            "FAULT: FAULT_RAIL_OVER_VOLT on Bus Voltage");
        }
        if ((msg->velocity[a]) > (10.0)) {
          current_fault.push_back(FAULT_RAIL_OVER_CURRENT);
          RCLCPP_WARN(
            this->get_logger(),
            "FAULT: OVER_CURRENT on Bus Voltage Current = %.2f A but Current limit = 10.0 A",
            msg->velocity[a]);
        } else if ((msg->velocity[a]) < (0.1)) {
          current_fault.push_back(FAULT_RAIL_OVER_CURRENT);

          RCLCPP_WARN(
            this->get_logger(),
            "FAULT: UNDER_CURRENT on Bus Voltage Current = %.2f A but Current minimum = 0.1 A",
            msg->velocity[a]);
        }
      } else if (msg->name[a] == "12V_Rail") {
        if ((msg->position[a]) < (12.0 * 0.9)) {
          volt_fault.push_back(FAULT_RAIL_UNDER_VOLT);
          RCLCPP_WARN(
            this->get_logger(),
            "FAULT: FAULT_RAIL_UNDER_VOLT on 12V Rail");
        } else if ((msg->position[a]) > (12.0 * 1.1)) {
          volt_fault.push_back(FAULT_RAIL_UNDER_VOLT);
          RCLCPP_WARN(
            this->get_logger(),
            "FAULT: FAULT_RAIL_OVER_VOLT on 12V Rail");
        }
        if ((msg->velocity[a]) > (5.0)) {
          current_fault.push_back(FAULT_RAIL_OVER_CURRENT);
          RCLCPP_WARN(
            this->get_logger(),
            "FAULT: OVER_CURRENT on 12V_Rail Current = %.2f A but Current limit = 5.0 A",
            msg->velocity[a]);
        } else if ((msg->velocity[a]) < (0.05)) {
          current_fault.push_back(FAULT_RAIL_OVER_CURRENT);
          RCLCPP_WARN(
            this->get_logger(),
            "FAULT: UNDER_CURRENT on 12V_Rail Current = %.2f A but Current minimum = 0.05 A",
            msg->velocity[a]);
        }
      } else if (msg->name[a] == "5V_Rail") {
        if ((msg->position[a]) < (5.0 * 0.9)) {
          volt_fault.push_back(FAULT_RAIL_UNDER_VOLT);
          RCLCPP_WARN(
            this->get_logger(),
            "FAULT: FAULT_RAIL_UNDER_VOLT on 5V Rail");
        } else if ((msg->position[a]) > (5.0 * 1.1)) {
          volt_fault.push_back(FAULT_RAIL_UNDER_VOLT);
          RCLCPP_WARN(
            this->get_logger(),
            "FAULT: FAULT_RAIL_OVER_VOLT on 5V Rail");
        }
        if ((msg->velocity[a]) > (5.0)) {
          current_fault.push_back(FAULT_RAIL_OVER_CURRENT);
          RCLCPP_WARN(
            this->get_logger(),
            "FAULT: OVER_CURRENT on 5V_Rail Current = %.2f A but Current limit = 5.0 A",
            msg->velocity[a]);
        } else if ((msg->velocity[a]) < (0.05)) {
          current_fault.push_back(FAULT_RAIL_OVER_CURRENT);
          RCLCPP_WARN(
            this->get_logger(),
            "FAULT: UNDER_CURRENT on 5V_Rail Current = %.2f A but Current minimum = 0.05 A",
            msg->velocity[a]);
        }
      } else if (msg->name[a] == "3_3V_Rail") {
        if ((msg->position[a]) < (3.3 * 0.9)) {
          volt_fault.push_back(FAULT_RAIL_UNDER_VOLT);
          RCLCPP_WARN(
            this->get_logger(),
            "FAULT: FAULT_RAIL_UNDER_VOLT on 3.3V Rail");
        } else if ((msg->position[a]) > (3.3 * 1.1)) {
          volt_fault.push_back(FAULT_RAIL_UNDER_VOLT);
          RCLCPP_WARN(
            this->get_logger(),
            "FAULT: FAULT_RAIL_OVER_VOLT on 3.3V Rail");
        }
        if ((msg->velocity[a]) > (3.0)) {
          current_fault.push_back(FAULT_RAIL_OVER_CURRENT);
          RCLCPP_WARN(
            this->get_logger(),
            "FAULT: OVER_CURRENT on 3.3V_Rail Current = %.2f A but Current limit = 3.0 A",
            msg->velocity[a]);
        } else if ((msg->velocity[a]) < (0.02)) {
          current_fault.push_back(FAULT_RAIL_OVER_CURRENT);
          RCLCPP_WARN(
            this->get_logger(),
            "FAULT: UNDER_CURRENT on 3.3V_Rail Current = %.2f A but Current minimum = 0.02 A",
            msg->velocity[a]);
        }
      }
    }
  }
}

void FaultsNode::timer_callback()
{
  // Clear rail faults at start of cycle to track only current measurement period
  this->volt_fault = {0.0, 0.0, 0.0, 0.0};
  this->current_fault = {0.0, 0.0, 0.0, 0.0};
  // battery_fault is NOT cleared as it maintains persistent state

  sensor_msgs::msg::JointState fault_msg;
  fault_msg.name = {"Bus_Voltage", "12V_Rail", "5V_Rail", "3_3V_Rail"};


  fault_publisher_->publish(fault_msg);
}

void FaultsNode::fault_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  sensor_msgs::msg::JointState control_msg;
  control_msg.name = control_names;
  control_msg.position.assign(control_names.size(), 1.0); // default = ON

  for (size_t i = 0; i < msg->position.size(); i++) {
    if (msg->position[i] == 2.0) { // voltage fault present - FAULT_RAIL_OVER_VOLT
      control_msg.position[i] = 0.0;
      continue; // already off, no need to check velocity
    }
    if (msg->velocity[i] == 3.0) { // current fault present - FAULT_RAIL_OVER_CURRENT = 3;
      control_msg.position[i] = 0.0;
    }
  }

  int index = 1;
  double valueToInsert;
  if (control_msg.position[0] == 0) {
    valueToInsert = 0.0;
  } else {
    valueToInsert = 1.0;
  }

  // iterator for position of msg
  std::vector<double>::iterator it = control_msg.position.begin() + index;

  // insert value at iterator's position
  control_msg.position.insert(it, valueToInsert);
  // this->voltage_rail_control_publisher_->publish(control_msg);
}

void FaultsNode::fault_injection(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  sensor_msgs::msg::JointState fault_value_msg;
  fault_value_msg.name = control_names;

  std::string name = msg->name[0];
  int val = msg->position[0];

  // Start with current state
  fault_value_msg.position = current_rail_states_;

  // Check for battery depleted fault (turns everything off)
  if (val == 6) {
    for (size_t i = 0; i < fault_value_msg.position.size(); i++) {
      fault_value_msg.position[i] = 0.0;
    }
  }
  // Check for rail-specific faults (over voltage or over current)
  else if (val == 2 || val == 3) {
    RailType rail = stringToRailType(name);

    if (rail == RailType::BusVoltage) {
      // Bus voltage affects all rails
      for (size_t i = 0; i < fault_value_msg.position.size(); i++) {
        fault_value_msg.position[i] = 0.0;
      }
    } else if (rail == RailType::Rail12V) {
      fault_value_msg.position[2] = 0.0;  // Turn off 12V rail only
    } else if (rail == RailType::Rail5V) {
      fault_value_msg.position[3] = 0.0;  // Turn off 5V rail only
    } else if (rail == RailType::Rail3_3V) {
      fault_value_msg.position[4] = 0.0;  // Turn off 3.3V rail only
    }
  }
  // Fault codes 0, 1, 4, 5 mean fault cleared - turn ON specific rail
  else if (val == 0 || val == 1 || val == 4 || val == 5) {
    RailType rail = stringToRailType(name);

    if (rail == RailType::BusVoltage) {
      fault_value_msg.position[0] = 1.0;
      fault_value_msg.position[1] = 1.0;
      fault_value_msg.position[4] = 1.0;
    } else if (rail == RailType::Rail12V) {
      fault_value_msg.position[2] = 1.0;
    } else if (rail == RailType::Rail5V) {
      fault_value_msg.position[3] = 1.0;
    } else if (rail == RailType::Rail3_3V) {
      fault_value_msg.position[4] = 1.0;
    }
  }

  current_rail_states_ = fault_value_msg.position;

  this->voltage_rail_control_publisher_->publish(fault_value_msg);
}
