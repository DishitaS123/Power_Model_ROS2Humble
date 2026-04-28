#include "battery.h"

using namespace std::chrono_literals;
using std::placeholders::_1;


BatteryNode::BatteryNode()
: Node("battery_node")
{
  // Declare and retrieve parameters from launch file
  this->declare_parameter<double>("battery_capacity_J", capacity_J);
  this->get_parameter("battery_capacity_J", capacity_J);

  this->declare_parameter<std::string>("integration_type", integration_type);
  this->get_parameter("integration_type", integration_type);

  // initialize sim time flag
  this->get_parameter("use_sim_time", use_sim_time);

  this->declare_parameter<double>("internal_battery_resistance_per_cell_Ohms", rbatt);
  this->get_parameter("internal_battery_resistance_per_cell_Ohms", rbatt);

  // Declare and create publishers and subscribers

  // Publisher - remaining capacity in Joules
  this->publisher_ =
    this->create_publisher<sensor_msgs::msg::JointState>("remaining_capacity_J", 10);

  // Publisher - battery voltage
  this->voltage_current_publisher = this->create_publisher<sensor_msgs::msg::JointState>(
    "/power_rail_distribution_v_a", 10);

  // Subscriber - power draw in Watts
  this->pwr_draw_subscriber = this->create_subscription<sensor_msgs::msg::JointState>(
    "total_power_draw_w", 10, std::bind(&BatteryNode::powerDrawMsg, this, _1));

  // Publisher - bus voltage
  this->bus_voltage_publisher_ = this->create_publisher<sensor_msgs::msg::JointState>(
    "/bus_voltage_v", 10);

  // define timer functions for callbacks.
  if (use_sim_time) {
    RCLCPP_INFO(this->get_logger(), "Using simulated time for battery model");
    this->timer_ = rclcpp::create_timer(
      this,
      // from rclcpp::Node
      this->get_clock(),
      rclcpp::Duration::from_seconds(1.0),
      std::bind(&BatteryNode::timer_callback, this));
  } else {
    RCLCPP_INFO(this->get_logger(), "Using system time for battery model");
    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(1000),
      std::bind(&BatteryNode::timer_callback, this));
  }
}

// listens for messages on power draw topic and sets position of JointState message
void BatteryNode::powerDrawMsg(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  if (!msg->position.empty()) {
    this->powerDrawWCallback = msg->position[0];
  } else {
    this->powerDrawWCallback = 0.0;
    RCLCPP_WARN(
      this->get_logger(),
      "Received empty message for battery power draw callback from loads in Watts");
  }
}

void BatteryNode::timer_callback()
{
  const rclcpp::Time t_now = this->get_clock()->now();
  bool validVals = true;

  // Handle first sample initialization
  if (!(this->have_prev)) {
    this->p_prev_W = this->powerDrawWCallback;
    this->t_prev = t_now;
    this->have_prev = true;

    auto initial_msg = sensor_msgs::msg::JointState();

    initial_msg.position.push_back(std::max(0.0, this->capacity_J - this->energy_used_J));

    RCLCPP_INFO(
      this->get_logger(), "Initial Battery capacity: %.3f J",
      std::max(0.0, this->capacity_J - this->energy_used_J));
    publisher_->publish(initial_msg);

    validVals = false;
  }

  double dt = 0.0;
  if (validVals) {
    dt = (t_now - this->t_prev).seconds();
    if (dt <= 0.0) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(),
        *this->get_clock(), 2000, "Non-positive dt (%.6f s)", dt);
      validVals = false;
    }
  }

  // Integration
  if (validVals) {
    double dE = 0.0;

    double rect_area;
    double tri_area;

    if (this->integration_type == "midpoint") {
      const double p_mid_W = 0.5 * (this->p_prev_W + this->powerDrawWCallback);
      dE = p_mid_W * dt;
    } else if (this->integration_type == "trapezoidal") {
      rect_area = this->p_prev_W * dt;
      tri_area = 0.5 * (this->powerDrawWCallback - this->p_prev_W) * dt;
      dE = rect_area + tri_area;
    }

    this->energy_used_J += dE;

    RCLCPP_INFO(this->get_logger(), "%f", this->energy_used_J);

    this->new_remaining_J = std::max(0.0, this->capacity_J - this->energy_used_J);
    this->new_remaining_J =
      std::min(this->capacity_J, this->new_remaining_J); // ensure we don't go over capacity

    auto message = sensor_msgs::msg::JointState();
    message.position.push_back(this->new_remaining_J);

    RCLCPP_INFO(
      this->get_logger(), "Battery capacity: %.3f J, energy used J: %.3f", this->new_remaining_J,
      this->energy_used_J);

    publisher_->publish(message);
  }

  // Update previous values
  this->p_prev_W = this->powerDrawWCallback;
  this->t_prev = t_now;

  // calculates bus voltage
  double bus_voltage_v = bus_voltage_calculation(
    interpolate_cell_voltage(), this->rbatt, this->powerDrawWCallback);

  // if the bus voltage is 0, sets the current of the battery to 0 to avoid NaN error
  if (bus_voltage_v == 0.0) {
    this->ibatt_amps = 0.0;
  } else {
    this->ibatt_amps = this->powerDrawWCallback / bus_voltage_v;
    RCLCPP_INFO(
      this->get_logger(), "REMOVE - Battery check powerDRAW: %.3f J, ibatt: %.3f", this->powerDrawWCallback,
      this->ibatt_amps);
  }
  auto battery_bus_message = sensor_msgs::msg::JointState();
  battery_bus_message.name.push_back("Bus_Voltage");
  battery_bus_message.position.push_back(bus_voltage_v);
  battery_bus_message.velocity.push_back(this->ibatt_amps);

  bus_voltage_publisher_->publish(battery_bus_message);

  // output check of bus voltage and battery current
  RCLCPP_INFO(
    this->get_logger(), "Bus voltage: %.2f V, Vbatt: %.2f V, Soc: %.2f", bus_voltage_v, this->vbatt,
    (this->new_remaining_J / this->capacity_J) * 100.0);
  RCLCPP_INFO(this->get_logger(), "Battery current: %.2f Amps", this->ibatt_amps);

  // publishes message to topic
  // voltage_current_publisher->publish(voltage_current_message);
}

// returns interpolated vbatt
double BatteryNode::interpolate_cell_voltage()
{
  // use our stored and constantly updating remaining_J to compute SOC
  double soc = (this->new_remaining_J / this->capacity_J) * 100.0;
  double ret = 0.0;
  // https://tobydriscoll.net/fnc-julia/localapprox/pwlin.html
  // using piecewise linear interpolation

  // p(x) = yk + (y(k+1) - yk)/(t(k+1) - tk) * (x - tk)

  // 4.2 v = 100%
  if (soc >= 76.0) {
    // 4.03 v = 76%
    ret = 4.03 + (4.2 - 4.03) / (100.0 - 76.0) * (soc - 76.0);
  } else if (soc >= 52.0) {
    // 3.86 v = 52%
    ret = 3.86 + (4.03 - 3.86) / (76.0 - 52.0) * (soc - 52.0);
  } else if (soc >= 42.0) {
    // 3.83 v = 42%
    ret = 3.83 + (3.86 - 3.83) / (52.0 - 42.0) * (soc - 42.0);
  } else if (soc >= 30.0) {
    // 3.79 v = 30%
    ret = 3.79 + (3.83 - 3.79) / (42.0 - 30.0) * (soc - 30.0);
  } else if (soc >= 11.0) {
    // 3.70 v = 11%
    ret = 3.70 + (3.79 - 3.70) / (30.0 - 11.0) * (soc - 11.0);
  } else {
    // 3.6 = 0%
    ret = 3.6 + (3.70 - 3.6) / (11.0 - 0.0) * soc;
  }

  // battery should fault at 15%.

  return ret; // should not reach here

}
