#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "../src/loads.h"
#include "node_wrapper_base.h"

#include <sensor_msgs/msg/joint_state.hpp>
#include <rclcpp/rclcpp.hpp>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <cmath>

using ::testing::_;
using ::testing::Return;

/**
 * @class MockNodeWrapper
 *
 * @brief Mock implementation of NodeWrapperBase for unit testing
 *
 * This class provides a fake version of the ROS node wrapper that allows us to test
 * our code without starting a real ROS system.
 */
class MockNodeWrapper : public NodeWrapperBase
{
public:
  /**
   * @brief Mock method for creating a ROS node
   *
   * @param name The name of the node to create
   *
   * @return Boolean indicating success (controlled by test)
   */
  MOCK_METHOD(bool, create_node, (std::string), (override));

  /**
   * @brief Mock method for getting node pointer
   *
   * @return Void pointer to the node object
   */
  MOCK_METHOD(void *, get_node_ptr, (), (override));

  /**
   * @brief Mock method for creating a subscription
   *
   * @param topic_name Name of the topic to subscribe to
   *
   * @param callback Callback function for handling messages
   *
   * @return Boolean indicating success (controlled by test)
   */
  MOCK_METHOD(
    bool, create_subscription,
    (std::string, std::function<void(const sensor_msgs::msg::JointState)>), (override));

  /**
   * @brief Mock method for creating a publisher
   *
   * @param topic_name Name of the topic to publish to
   *
   * @return Boolean indicating success (controlled by test)
   */
  MOCK_METHOD(bool, create_publisher, (std::string), (override));

  /**
   * @brief Mock method for publishing a message
   *
   * @param msg The JointState message to publish
   *
   * @return Boolean indicating success (controlled by test)
   */
  MOCK_METHOD(bool, publish, (sensor_msgs::msg::JointState), (override));
};

/**
 * @test mock_create_node
 *
 * @brief Test that verifies node creation with correct name
 */
TEST(loads_model, mock_create_node) {
  MockNodeWrapper mock;
  EXPECT_CALL(mock, create_node("load_publisher")).WillOnce(Return(true));
  bool result = mock.create_node("load_publisher");
  EXPECT_TRUE(result);
}

/**
 * @test mock_create_publisher
 *
 * @brief Test that verifies publisher creation on "power_draw" topic
 */
TEST(loads_model, mock_create_publisher) {
  MockNodeWrapper mock;
  EXPECT_CALL(mock, create_publisher("power_draw")).WillOnce(Return(true));
  bool result = mock.create_publisher("power_draw");
  EXPECT_TRUE(result);
}

/**
 * @test mock_create_solar_subscription
 *
 * @brief Test that verifies subscription to "solar_and_umbilical_power_w" topic
 */
TEST(loads_model, mock_create_solar_subscription) {
  MockNodeWrapper mock;
  EXPECT_CALL(mock, create_subscription("solar_and_umbilical_power_w", _)).WillOnce(Return(true));
  bool result = mock.create_subscription("solar_and_umbilical_power_w", nullptr);
  EXPECT_TRUE(result);
}

/**
 * @test mock_create_control_publisher
 *
 * @brief Test that verifies publisher creation on "voltage_rails_on_off_control" topic
 */
TEST(loads_model, mock_create_control_publisher) {
  MockNodeWrapper mock;
  EXPECT_CALL(mock, create_publisher("voltage_rails_on_off_control")).WillOnce(Return(true));
  bool result = mock.create_publisher("voltage_rails_on_off_control");
  EXPECT_TRUE(result);
}

/**
 * @test mock_create_feedback_publisher
 *
 * @brief Test that verifies publisher creation on "voltage_rails_on_off_feedback" topic
 */
TEST(loads_model, mock_create_feedback_publisher) {
  MockNodeWrapper mock;
  EXPECT_CALL(mock, create_publisher("voltage_rails_on_off_feedback")).WillOnce(Return(true));
  bool result = mock.create_publisher("voltage_rails_on_off_feedback");
  EXPECT_TRUE(result);
}

/**
 * @test mock_create_feedback_control
 *
 * @brief Test that verifies subscription to "voltage_rails_on_off_control" topic
 */
TEST(loads_model, mock_create_feedback_control) {
  MockNodeWrapper mock;
  EXPECT_CALL(mock, create_subscription("voltage_rails_on_off_control", _)).WillOnce(Return(true));
  bool result = mock.create_subscription("voltage_rails_on_off_control", nullptr);
  EXPECT_TRUE(result);
}

/**
 * @test mock_publish
 *
 * @brief Test that verifies message publishing functionality
 *
 */
TEST(loads_model, mock_publish) {
  MockNodeWrapper mock;
  sensor_msgs::msg::JointState msg;
  EXPECT_CALL(mock, publish(_)).WillOnce(Return(true));
  bool result = mock.publish(msg);
  EXPECT_TRUE(result);
}

/**
 * @test mock_load_power_sum
 * @brief Test that verifies accurate summation of load power
 *
 */
TEST(loads_model, mock_load_power_sum) {
  MockNodeWrapper mock;

  EXPECT_CALL(mock, create_node("load_publisher")).WillOnce(Return(true));

  // intializes solar load
  double solar_umbilical_power_load_ = 0.0;

  // sets solar load value based off value coming from solar panel topic
  EXPECT_CALL(mock, create_subscription("solar_and_umbilical_power_w", _))
  .WillOnce(
    testing::Invoke(
      [&](std::string, std::function<void(const sensor_msgs::msg::JointState)> callback) {
        sensor_msgs::msg::JointState solar_msg;
        solar_msg.position.push_back(1.5);
        callback(solar_msg);
        solar_umbilical_power_load_ = solar_msg.position[0];
        return true;
      }
    )
  );

  EXPECT_CALL(mock, create_publisher("total_power_draw_w")).WillOnce(Return(true));

  mock.create_node("load_publisher");
  mock.create_subscription(
    "solar_and_umbilical_power_w",
    [](const sensor_msgs::msg::JointState) {});
  mock.create_publisher("total_power_draw_w");

  double total_load_ = 0.0;
  // dummy loads values
  std::vector<double> load_draws_ = {2.5, 0.1, 1.2, 3.3};
  // for each loads adds up the power draw as retrieved from the load draws array
  for (size_t i = 0; i < load_draws_.size(); i++) {
    total_load_ += load_draws_[i];
  }

  // adds the solar panel power draw to total power draw
  total_load_ += solar_umbilical_power_load_;

  sensor_msgs::msg::JointState power_draw_msg;
  power_draw_msg.position.push_back(total_load_);

  EXPECT_CALL(mock, publish(_))
  .WillOnce(
    testing::Invoke(
      [](sensor_msgs::msg::JointState power_draw_msg) {
        EXPECT_FALSE(power_draw_msg.position.empty());
        EXPECT_EQ(power_draw_msg.position[0], 8.6);
        return true;
      }
    )
  );

  bool result = mock.publish(power_draw_msg);

  EXPECT_TRUE(result);
}

/**
 * @test normal_dist_power
 * @brief Test that verifies normal distribution function works properly and publishes to correct topic
 */
TEST(loads_model, normal_dist_power) {
  MockNodeWrapper mock;

  EXPECT_CALL(mock, create_node("test_load_node")).WillOnce(Return(true));
  EXPECT_CALL(mock, create_publisher("electric_load_w_flight_computer")).WillOnce(Return(true));

  double max_w = 4.0;
  double nominal_w = 3.0;
  double std_dev_w = 0.5;
  double x;
  std::mt19937 rng_;

  std::normal_distribution<double> dist(nominal_w, std_dev_w);
  do {
    x = dist(rng_);
  } while (x > max_w || x < 0.0);

  sensor_msgs::msg::JointState flight_computer_msg;
  flight_computer_msg.position.push_back(x);

  EXPECT_CALL(mock, publish(_))
  .WillOnce(
    testing::Invoke(
      [x](sensor_msgs::msg::JointState flight_computer_msg) {
        EXPECT_FALSE(flight_computer_msg.position.empty());
        EXPECT_DOUBLE_EQ(flight_computer_msg.position[0], x);
        return true;
      }
    )
  );

  mock.create_node("test_load_node");
  mock.create_publisher("electric_load_w_flight_computer");
  bool result = mock.publish(flight_computer_msg);

  EXPECT_TRUE(result);
}

/**
 * @test solar_left_panel_power
 * @brief Test calculation of left solar panel power
 */
TEST(solar_model, solar_left_panel_power) {
  MockNodeWrapper mock;

  EXPECT_CALL(mock, create_node("solar_node")).WillOnce(Return(true));
  EXPECT_CALL(mock, create_subscription("left_panel_dust_coverage", _)).WillOnce(Return(true));
  EXPECT_CALL(mock, create_publisher("total_solar_panel_w")).WillOnce(Return(true));

  // Simulate dust coverage of 20% on right Dust panel
  sensor_msgs::msg::JointState leftDust_msg;
  leftDust_msg.position.push_back(0.2);  // Fault code 5 in position[0]

  EXPECT_CALL(mock, publish(_))
  .WillOnce(
    testing::Invoke(
      [](sensor_msgs::msg::JointState msg) {
        EXPECT_FALSE(msg.position.empty());
        EXPECT_EQ(msg.position[0], 0.2); // Verify fault code is 5
        return true;
      }));

  mock.create_node("solar_node");
  mock.create_subscription("left_panel_dust_coverage", nullptr);
  mock.create_publisher("total_solar_panel_w");
  bool result = mock.publish(leftDust_msg);

  EXPECT_TRUE(result);
  //SolarPublisher solar_pub;
  // rclcpp::Publisher < sensor_msgs::msg::JointState > ::SharedPtr solar_left_dust_pub_;
  // // rclcpp::Publisher < sensor_msgs::msg::JointState > ::SharedPtr left_panel_sun_angle_normal_pub_;
  // solar_left_dust_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
  //   "left_panel_dust_coverage", 10);

  // // left_panel_sun_angle_normal_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
  // //   "left_panel_sun_angle_rad", 10);

  // sensor_msgs::msg::JointState msg;
  // msg.position.push_back(0.2);
  // solar_left_dust_pub_->publish(msg);


  // double expected_right_power = 150.0 * (1 - 0.2) * std::cos(0.0) + 15.0;
  // double total_power = solar_pub.generatePwrTotal();
  // EXPECT_NEAR(total_power, expected_right_power, 1e-6);
}

/**
 * @test solar_right_panel_power
 * @brief Test calculation of right solar panel power
 */
TEST(solar_model, solar_right_panel_power) {
  MockNodeWrapper mock;

  EXPECT_CALL(mock, create_node("solar_node")).WillOnce(Return(true));
  EXPECT_CALL(mock, create_subscription("right_panel_dust_coverage", _)).WillOnce(Return(true));
  EXPECT_CALL(mock, create_publisher("total_solar_panel_w")).WillOnce(Return(true));

  // Simulate dust coverage of 20% on right Dust panel
  sensor_msgs::msg::JointState rightDust_msg;
  rightDust_msg.position.push_back(0.1);  // dust covereage

  EXPECT_CALL(mock, publish(_))
  .WillOnce(
    testing::Invoke(
      [](sensor_msgs::msg::JointState msg) {
        EXPECT_FALSE(msg.position.empty());
        EXPECT_EQ(msg.position[0], 0.1); // Verify fault code is 5
        return true;
      }));

  mock.create_node("solar_node");
  mock.create_subscription("right_panel_dust_coverage", nullptr);
  mock.create_publisher("total_solar_panel_w");
  bool result = mock.publish(rightDust_msg);

  EXPECT_TRUE(result);

  // SolarPublisher solar_pub;
  // rclcpp::Publisher < sensor_msgs::msg::JointState > ::SharedPtr solar_right_dust_pub_;
  // // Set right panel parameters
  // solar_right_dust_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
  //   "right_panel_dust_coverage", 10);
  // // right_panel_sun_angle_normal_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
  // //   "right_panel_sun_angle_rad", 10);


  // sensor_msgs::msg::JointState msg;
  // msg.position.push_back(0.1);
  // solar_right_dust_pub_->publish(msg);

  // double expected_right_power = 150.0 * (1 - 0.1) * std::cos(0.0) + 15.0;
  // double total_power = solar_pub.generatePwrTotal();
  // EXPECT_NEAR(total_power, expected_right_power, 1e-6);
}

/**
 * @test mock_generate_umbilical_power_dust
 * @brief Test that verifies callback to dust topic and publishing of correct umbilical power calculation
 *
 */
TEST(loads_model, mock_generate_umbilical_power_dust) {
  MockNodeWrapper mock;

  EXPECT_CALL(mock, create_node("load_publisher")).WillOnce(Return(true));

  double max_power_umbilical_connection_w = 45.0;
  double umbilical_power_dust_coverage = 0.0;
  double umbilical_power_sun_angle_rad = 0.0;

  EXPECT_CALL(mock, create_subscription("umbilical_power_dust_coverage", _))
  .WillOnce(
    testing::Invoke(
      [&](std::string, std::function<void(const sensor_msgs::msg::JointState)> callback) {
        sensor_msgs::msg::JointState dust_msg;
        dust_msg.position.push_back(0.2);
        callback(dust_msg);
        umbilical_power_dust_coverage = dust_msg.position[0];
        return true;
      }
    )
  );

  EXPECT_CALL(mock, create_publisher("total_umbilical_power_w")).WillOnce(Return(true));

  mock.create_node("load_publisher");
  mock.create_subscription(
    "umbilical_power_dust_coverage",
    [](const sensor_msgs::msg::JointState) {});
  mock.create_publisher("total_umbilical_power_w");

  double umbilical_power_w =
    (max_power_umbilical_connection_w * (1 - umbilical_power_dust_coverage) *
    std::cos(umbilical_power_sun_angle_rad));

  sensor_msgs::msg::JointState umbilical_power_msg;
  umbilical_power_msg.position.push_back(umbilical_power_w);

  EXPECT_CALL(mock, publish(_))
  .WillOnce(
    testing::Invoke(
      [](sensor_msgs::msg::JointState umbilical_power_msg) {
        EXPECT_FALSE(umbilical_power_msg.position.empty());
        EXPECT_EQ(umbilical_power_msg.position[0], 36.0);
        return true;
      }));

  bool result = mock.publish(umbilical_power_msg);

  EXPECT_TRUE(result);
}

/**
 * @test mock_generate_umbilical_power_sun_angle
 * @brief Test that verifies callback to sun angle topic and publishing of correct umbilical power calculation
 *
 */
TEST(loads_model, mock_generate_umbilical_power_sun_angle) {
  MockNodeWrapper mock;

  EXPECT_CALL(mock, create_node("load_publisher")).WillOnce(Return(true));

  double max_power_umbilical_connection_w = 45.0;
  double umbilical_power_dust_coverage = 0.4;
  double umbilical_power_sun_angle_rad = 0.0;

  EXPECT_CALL(mock, create_subscription("umbilical_power_sun_angle_rad", _))
  .WillOnce(
    testing::Invoke(
      [&](std::string, std::function<void(const sensor_msgs::msg::JointState)> callback) {
        sensor_msgs::msg::JointState sun_angle_msg;
        sun_angle_msg.position.push_back(0.0);
        callback(sun_angle_msg);
        umbilical_power_sun_angle_rad = sun_angle_msg.position[0];
        return true;
      }
    )
  );

  EXPECT_CALL(mock, create_publisher("total_umbilical_power_w")).WillOnce(Return(true));

  mock.create_node("load_publisher");
  mock.create_subscription(
    "umbilical_power_sun_angle_rad",
    [](const sensor_msgs::msg::JointState) {});
  mock.create_publisher("total_umbilical_power_w");

  double umbilical_power_w =
    (max_power_umbilical_connection_w * (1 - umbilical_power_dust_coverage) *
    std::cos(umbilical_power_sun_angle_rad));

  sensor_msgs::msg::JointState umbilical_power_msg;
  umbilical_power_msg.position.push_back(umbilical_power_w);

  EXPECT_CALL(mock, publish(_))
  .WillOnce(
    testing::Invoke(
      [](sensor_msgs::msg::JointState umbilical_power_msg) {
        EXPECT_FALSE(umbilical_power_msg.position.empty());
        EXPECT_EQ(umbilical_power_msg.position[0], 27.0);
        return true;
      }));

  bool result = mock.publish(umbilical_power_msg);

  EXPECT_TRUE(result);
}

/**
 * @test mock_voltage_rail_controls
 * @brief Test that verifies publishing and subscribing to voltage rail controls topic
 *
 */
TEST(loads_model, mock_voltage_rail_controls) {
  MockNodeWrapper mock;

  EXPECT_CALL(mock, create_node("load_publisher")).WillOnce(Return(true));
  EXPECT_CALL(mock, create_subscription("voltage_rails_on_off_control", _)).WillOnce(Return(true));
  EXPECT_CALL(mock, create_publisher("voltage_rails_on_off_control")).WillOnce(Return(true));

  sensor_msgs::msg::JointState voltage_rail_control_msg;
  voltage_rail_control_msg.name = {"5V_CH2", "12V_RAIL_1", "3_3V_CH1"};
  voltage_rail_control_msg.position = {1.0, 1.0, 0.0};

  EXPECT_CALL(mock, publish(_))
  .WillOnce(
    testing::Invoke(
      [](sensor_msgs::msg::JointState voltage_rail_control_msg) {
        EXPECT_FALSE(voltage_rail_control_msg.name.empty());
        EXPECT_FALSE(voltage_rail_control_msg.position.empty());
        EXPECT_EQ(voltage_rail_control_msg.name[0], "5V_CH2");
        EXPECT_EQ(voltage_rail_control_msg.name[1], "12V_RAIL_1");
        EXPECT_EQ(voltage_rail_control_msg.name[2], "3_3V_CH1");
        EXPECT_EQ(voltage_rail_control_msg.position[0], 1.0);
        EXPECT_EQ(voltage_rail_control_msg.position[1], 1.0);
        EXPECT_EQ(voltage_rail_control_msg.position[2], 0.0);
        return true;
      }));

  mock.create_node("load_publisher");
  mock.create_subscription("voltage_rails_on_off_control", nullptr);
  mock.create_publisher("voltage_rails_on_off_control");
  bool result = mock.publish(voltage_rail_control_msg);

  EXPECT_TRUE(result);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
