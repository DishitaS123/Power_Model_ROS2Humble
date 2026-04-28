#include "solar.h"
#include <rclcpp/create_timer.hpp>

using namespace std::chrono_literals;
using std::placeholders::_1;


SolarPublisher::SolarPublisher()
: Node("solar_publisher")
{
  this->seed = this->declare_parameter<int>("seed", 0);
  rng_.seed(this->seed);

  this->declare_parameter("max_power_left_w", 0.0);
  this->declare_parameter("max_power_right_w", 0.0);
  this->declare_parameter("max_power_umbilical_connection_w", 0.0);

  this->init();

  this->publisher_ = this->create_publisher<sensor_msgs::msg::JointState>(
    "solar_and_umbilical_power_w", 10);

  this->get_parameter("use_sim_time", use_sim_time);

  this->left_panel_dust_coverage_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
    "left_panel_dust_coverage", 10,
    std::bind(&SolarPublisher::leftDustCallback, this, _1));

  this->right_panel_dust_coverage_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
    "right_panel_dust_coverage", 10,
    std::bind(&SolarPublisher::rightDustCallback, this, _1));

  this->umbilical_power_dust_coverage_sub_ =
    this->create_subscription<sensor_msgs::msg::JointState>(
    "umbilical_power_dust_coverage", 10,
    std::bind(&SolarPublisher::umbilicalPowerDustCallback, this, _1));

  this->left_panel_sun_angle_norm_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
    "left_panel_sun_angle_rad", 10,
    std::bind(&SolarPublisher::leftSunAngleCallback, this, _1));

  this->right_panel_sun_angle_norm_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
    "right_panel_sun_angle_rad", 10,
    std::bind(&SolarPublisher::rightSunAngleCallback, this, _1));

  this->umbilical_power_sun_angle_norm_sub_ =
    this->create_subscription<sensor_msgs::msg::JointState>(
    "umbilical_power_sun_angle_rad", 10,
    std::bind(&SolarPublisher::umbilicalPowerSunAngleCallback, this, _1));

  if (use_sim_time) {
    RCLCPP_INFO(this->get_logger(), "Using simulated time for solar model");
    // Create timer using the node's clock (respects use_sim_time parameter)
    this->timer_ = rclcpp::create_timer(
      this,
      // from rclcpp::Node
      this->get_clock(),
      rclcpp::Duration::from_seconds(2.0),
      std::bind(&SolarPublisher::send_message, this));
  } else {
    RCLCPP_INFO(this->get_logger(), "Using system time for solar model");
    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(1000),  // publish every (1 second)
      std::bind(&SolarPublisher::send_message, this));
  }
}

void SolarPublisher::init()
{
  this->max_power_left_w = this->get_parameter("max_power_left_w").as_double();

  this->max_power_right_w = this->get_parameter("max_power_right_w").as_double();

  this->max_power_umbilical_connection_w =
    this->get_parameter("max_power_umbilical_connection_w").as_double();

  this->sun_angle_rad_right = 0.0;
  this->dust_coverage_right = 0.0;
  this->sun_angle_rad_left = 0.0;
  this->dust_coverage_left = 0.0;
  this->umbilical_power_sun_angle_rad = 0.0;
  this->umbilical_power_dust_coverage = 0.0;
}

double SolarPublisher::generatePwrTotal()
{
  double solar_load_left_w =
    (this->max_power_left_w * (1 - this->dust_coverage_left) * std::cos(
      this->sun_angle_rad_left));

  double solar_load_right_w =
    (this->max_power_right_w * (1 - this->dust_coverage_right) *
    std::cos(this->sun_angle_rad_right));

  double pwr_w =
    (this->max_power_umbilical_connection_w * (1 - this->umbilical_power_dust_coverage) * std::cos(
      this->umbilical_power_sun_angle_rad));

  return solar_load_left_w + solar_load_right_w + pwr_w;
}

void SolarPublisher::leftDustCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  if (!msg->position.empty()) {
    this->dust_coverage_left = msg->position[0];
  } else {
    this->dust_coverage_left = 0;
    RCLCPP_WARN(this->get_logger(), "Received empty message for left dust coverage");
  }
}

void SolarPublisher::rightDustCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  if (!msg->position.empty()) {
    this->dust_coverage_right = msg->position[0];
  } else {
    this->dust_coverage_right = 0;
    RCLCPP_WARN(this->get_logger(), "Received empty message for right dust coverage");
  }
}

void SolarPublisher::umbilicalPowerDustCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  if (!msg->position.empty()) {
    this->umbilical_power_dust_coverage = msg->position[0];
  } else {
    this->umbilical_power_dust_coverage = 0;
    RCLCPP_WARN(this->get_logger(), "Received empty message for umbilical power dust coverage");
  }
}

void SolarPublisher::leftSunAngleCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  if (!msg->position.empty()) {
    this->sun_angle_rad_left = msg->position[0];
  } else {
    this->sun_angle_rad_left = 0;
    RCLCPP_WARN(this->get_logger(), "Received empty message for left sun angle");
  }
}

void SolarPublisher::rightSunAngleCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  if (!msg->position.empty()) {
    this->sun_angle_rad_right = msg->position[0];
  } else {
    this->sun_angle_rad_right = 0;
    RCLCPP_WARN(this->get_logger(), "Received empty message for right sun angle");
  }
}

void SolarPublisher::umbilicalPowerSunAngleCallback(
  const sensor_msgs::msg::JointState::SharedPtr msg)
{
  if (!msg->position.empty()) {
    this->umbilical_power_sun_angle_rad = msg->position[0];
  } else {
    this->umbilical_power_sun_angle_rad = 0;
    RCLCPP_WARN(this->get_logger(), "Received empty message for umbilical power sun angle");
  }
}

void SolarPublisher::send_message()
{
  double total_solar_and_umbilical_power_w = (this->generatePwrTotal()) * -1; //Negative to represent power generation
  // create message of type joint state
  auto message = sensor_msgs::msg::JointState();

  // name of the message is the total calculated power draw (calculated before this point)
  message.name.push_back("total_solar_panel_and_umbilical_power_w");

  // push back just position
  message.position.push_back(total_solar_and_umbilical_power_w);

  RCLCPP_INFO(
    this->get_logger(), "Publishing Total Solar Panel and Umbilical Power %.2f W (Solar Panel: Left-Dust: %.2f%%, Right-Dust: %.2f%%, Left-angle: %.2f rad, Right-angle: %.2f rad) (Umbilical Power: Dust: %.2f%%, Sun-angle: %.2f rad)",
    total_solar_and_umbilical_power_w, ((this->dust_coverage_left) * 100),
    ((this->dust_coverage_right) * 100), this->sun_angle_rad_left,
    this->sun_angle_rad_right, this->umbilical_power_dust_coverage * 100,
    this->umbilical_power_sun_angle_rad);

  publisher_->publish(message);
}
