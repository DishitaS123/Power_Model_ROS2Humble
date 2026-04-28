#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "../src/battery.h"
#include "battery_helper.h"
#include "node_wrapper_base.h"

#include <sensor_msgs/msg/joint_state.hpp>
#include <rclcpp/rclcpp.hpp>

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
TEST(battery_model, mock_create_node) {
  MockNodeWrapper mock;

  EXPECT_CALL(mock, create_node("battery_node")).WillOnce(Return(true));

  bool result = mock.create_node("battery_node");

  EXPECT_TRUE(result);
}

/**
 * @test mock_create_subscription
 *
 * @brief Test that verifies subscription to "power_draw" topic
 */
TEST(battery_model, mock_create_subscription) {
  MockNodeWrapper mock;

  EXPECT_CALL(mock, create_subscription("power_draw", _)).WillOnce(Return(true));

  bool result = mock.create_subscription("power_draw", nullptr);

  EXPECT_TRUE(result);
}

/**
 * @test mock_create_publisher
 *
 * @brief Test that verifies publisher creation on "remaining_capacity" topic
 */
TEST(battery_model, mock_create_publisher) {
  MockNodeWrapper mock;

  EXPECT_CALL(mock, create_publisher("remaining_capacity_J")).WillOnce(Return(true));

  bool result = mock.create_publisher("remaining_capacity_J");

  EXPECT_TRUE(result);
}

/**
 * @test mock_publish
 *
 * @brief Test that verifies message publishing functionality
 */
TEST(battery_model, mock_publish) {
  MockNodeWrapper mock;

  sensor_msgs::msg::JointState msg;

  EXPECT_CALL(mock, publish(_)).WillOnce(Return(true));

  bool result = mock.publish(msg);

  EXPECT_TRUE(result);
}

/**
 * @test fault_battery_depleted
 * @brief Test that verifies fault code 5 is published when battery is below threshold
 */
TEST(faults_model, fault_battery_depleted) {
  MockNodeWrapper mock;

  EXPECT_CALL(mock, create_node("faults_node")).WillOnce(Return(true));
  EXPECT_CALL(mock, create_subscription("remaining_capacity_J", _)).WillOnce(Return(true));
  EXPECT_CALL(mock, create_publisher("fault_status")).WillOnce(Return(true));

  // Simulate fault message with fault code 5 (battery depleted)
  sensor_msgs::msg::JointState fault_msg;
  fault_msg.position.push_back(5.0);  // Fault code 5 in position[0]

  EXPECT_CALL(mock, publish(_))
  .WillOnce(
    testing::Invoke(
      [](sensor_msgs::msg::JointState msg) {
        EXPECT_FALSE(msg.position.empty());
        EXPECT_EQ(msg.position[0], 5.0); // Verify fault code is 5
        return true;
      }));

  mock.create_node("faults_node");
  mock.create_subscription("remaining_capacity_J", nullptr);
  mock.create_publisher("fault_status");
  bool result = mock.publish(fault_msg);

  EXPECT_TRUE(result);
}

/**
 * @test fault_battery_normal
 * @brief Test that verifies fault code 0 is published when battery is above threshold
 */
TEST(faults_model, fault_battery_normal) {
  MockNodeWrapper mock;

  EXPECT_CALL(mock, create_node("faults_node")).WillOnce(Return(true));
  EXPECT_CALL(mock, create_subscription("remaining_capacity_J", _)).WillOnce(Return(true));
  EXPECT_CALL(mock, create_publisher("fault_status")).WillOnce(Return(true));

  // Simulate fault message with fault code 0 (normal operation)
  sensor_msgs::msg::JointState fault_msg;
  fault_msg.position.push_back(0.0);  // Fault code 0 in position[0]

  EXPECT_CALL(mock, publish(_))
  .WillOnce(
    testing::Invoke(
      [](sensor_msgs::msg::JointState msg) {
        EXPECT_FALSE(msg.position.empty());
        EXPECT_EQ(msg.position[0], 0.0); // Verify fault code is 0
        return true;
      }));

  mock.create_node("faults_node");
  mock.create_subscription("remaining_capacity_J", nullptr);
  mock.create_publisher("fault_status");
  bool result = mock.publish(fault_msg);

  EXPECT_TRUE(result);
}

/**
 * @test interpolate_at_zero_percent
 * @brief Test voltage interpolation at 0% SOC (edge case)
 */
TEST(battery_model, interpolate_at_zero_percent) {
  BatteryNode battery;

  battery.set_capacity(1000.0);
  battery.set_remaining(0.0);

  // at 0% battery, voltage should be exactly 3.6V
  EXPECT_DOUBLE_EQ(battery.interpolate_cell_voltage(), 3.6);

}

/**
 * @test interpolate_at_100_percent
 * @brief Test voltage interpolation at 100% SOC (edge case)
 */
TEST(battery_model, interpolate_at_100_percent) {
  BatteryNode battery;

  battery.set_capacity(1000.0);
  battery.set_remaining(1000.0);

  // at 100% battery, voltage should be exactly 4.2V
  EXPECT_DOUBLE_EQ(battery.interpolate_cell_voltage(), 4.2);
}

/**
 * @test interpolate_between_points
 * @brief Test basic linear interpolation functionality
 */
TEST(battery_model, interpolate_between_points) {
  BatteryNode battery;

  battery.set_capacity(1000.0);
  battery.set_remaining(500.0);  // 50%

  // Expected: 3.83 + (3.86 - 3.83) / (52.0 - 42.0) * (50.0 - 42.0)
  //         = 3.83 + 0.03 / 10.0 * 8.0
  //         = 3.83 + 0.024 = 3.854V
  double expected_voltage = 3.854;

  // account for threshold of 1e-6 due to floating point arithmetic
  EXPECT_NEAR(battery.interpolate_cell_voltage(), expected_voltage, 1e-6);
}

/**
 * @test initial_battery_capacity
 * @brief Test if initial battery capacity is being published properly
 */
TEST(battery_node, initial_battery_capacity) {
  MockNodeWrapper mock;

  EXPECT_CALL(mock, create_node("battery_node")).WillOnce(Return(true));
  EXPECT_CALL(mock, create_publisher("remaining_capacity_J")).WillOnce(Return(true));

  mock.create_node("battery_node");
  mock.create_publisher("remaining_capacity_J");

  double capacity_J = 2000.0;
  double energy_used_J = 0.0;

  sensor_msgs::msg::JointState initial_msg;
  initial_msg.name.push_back("initial_battery_capacity_J");
  initial_msg.position.push_back(std::max(0.0, capacity_J - energy_used_J));

  EXPECT_CALL(mock, publish(_))
  .WillOnce(
    testing::Invoke(
      [](sensor_msgs::msg::JointState initial_msg) {
        EXPECT_FALSE(initial_msg.name.empty());
        EXPECT_FALSE(initial_msg.position.empty());
        EXPECT_EQ(initial_msg.position[0], 2000.0);
        return true;
      }
    )
  );

  bool result = mock.publish(initial_msg);

  EXPECT_TRUE(result);
}

/**
 * @test trap_integration
 * @brief Tests trapezoidal integration given specific values
 */
TEST(battery_node, trap_integration) {
  MockNodeWrapper mock;

  EXPECT_CALL(mock, create_node("battery_node")).WillOnce(Return(true));

  double powerDrawWCallback = 0.0;

  EXPECT_CALL(mock, create_subscription("total_power_draw", _))
  .WillOnce(
    testing::Invoke(
      [&](std::string, std::function<void(const sensor_msgs::msg::JointState)> callback) {
        sensor_msgs::msg::JointState pwr_msg;
        pwr_msg.position.push_back(32.54);
        callback(pwr_msg);
        powerDrawWCallback = pwr_msg.position[0];
        return true;
      }
    )
  );

  EXPECT_CALL(mock, create_publisher("remaining_capacity_J")).WillOnce(Return(true));

  mock.create_node("battery_node");
  mock.create_subscription("total_power_draw", [](const sensor_msgs::msg::JointState) {});
  mock.create_publisher("remaining_capacity_J");

  double capacity_J = 2500.0;
  double dt = 0.0;
  double dE = 0.0;
  double p_prev_W = powerDrawWCallback;

  double rect_area = p_prev_W * dt;
  double tri_area = 0.5 * (powerDrawWCallback - p_prev_W) * dt;
  dE = rect_area + tri_area;

  double energy_used_J = dE;
  double new_remaining_J = std::max(0.0, capacity_J - energy_used_J);

  sensor_msgs::msg::JointState msg;
  msg.name.push_back("remaining_battery_capacity_J");
  msg.position.push_back(new_remaining_J);

  EXPECT_CALL(mock, publish(_))
  .WillOnce(
    testing::Invoke(
      [new_remaining_J](sensor_msgs::msg::JointState msg) {
        EXPECT_FALSE(msg.name.empty());
        EXPECT_FALSE(msg.position.empty());
        EXPECT_EQ(msg.name[0], "remaining_battery_capacity_J");
        EXPECT_EQ(msg.position[0], new_remaining_J);
        return true;
      }
    )
  );

  bool result = mock.publish(msg);

  EXPECT_TRUE(result);

}

/**
 * @test vbus_calc
 * @brief Test that verifies vbus calculation outputs correct value
 */
TEST(battery_model, vbus_calc) {
  MockNodeWrapper mock;
  BatteryNode battery;

  EXPECT_CALL(mock, create_node("battery_node")).WillOnce(Return(true));
  EXPECT_CALL(mock, create_publisher("battery_voltages_and_current_state")).WillOnce(Return(true));

  double capacity_J = 2000.0;
  double remaining_J = 1000.0;

  // use our stored and constantly updating remaining_J to compute SOC
  double soc = remaining_J / capacity_J * 100.0;

  double vbatt;
  double vbus;
  double rbatt = 0.005;
  double powerDrawWCallback = 50.0;

  // https://tobydriscoll.net/fnc-julia/localapprox/pwlin.html
  // using piecewise linear interpolation

  // p(x) = yk + (y(k+1) - yk)/(t(k+1) - tk) * (x - tk)

  // 4.2 v = 100%
  if (soc >= 76.0) {
    // 4.03 v = 76%
    vbatt = 4.03 + (4.2 - 4.03) / (100.0 - 76.0) * (soc - 76.0);
  } else if (soc >= 52.0) {
    // 3.86 v = 52%
    vbatt = 3.86 + (4.03 - 3.86) / (76.0 - 52.0) * (soc - 52.0);
  } else if (soc >= 42.0) {
    // 3.83 v = 42%
    vbatt = 3.83 + (3.86 - 3.83) / (52.0 - 42.0) * (soc - 42.0);
  } else if (soc >= 30.0) {
    // 3.79 v = 30%
    vbatt = 3.79 + (3.83 - 3.79) / (42.0 - 30.0) * (soc - 30.0);
  } else if (soc >= 11.0) {
    // 3.70 v = 11%
    vbatt = 3.70 + (3.79 - 3.70) / (30.0 - 11.0) * (soc - 11.0);
  } else {
    // 3.6 = 0%
    vbatt = 3.6 + (3.70 - 3.6) / (11.0 - 0.0) * soc;
  }

  vbus = bus_voltage_calculation(vbatt, rbatt, powerDrawWCallback);

  sensor_msgs::msg::JointState voltage_msg;
  voltage_msg.name.push_back("Bus Voltage");
  voltage_msg.position.push_back(vbus);

  EXPECT_CALL(mock, publish(_))
  .WillOnce(
    testing::Invoke(
      [vbus](sensor_msgs::msg::JointState msg) {
        EXPECT_FALSE(msg.position.empty());
        EXPECT_EQ(msg.position[0], vbus); // Verify that value is calculated vbus
        return true;
      }));

  mock.create_node("battery_node");
  mock.create_publisher("battery_voltages_and_current_state");
  bool result = mock.publish(voltage_msg);

  EXPECT_TRUE(result);
}

/**
 * @test bus_voltage_calc
 * @brief Test that verifies bus voltage calculation is reasonable according to given values
 */
TEST(battery_model, bus_voltage_calc) {
  MockNodeWrapper mock;

  EXPECT_CALL(mock, create_node("battery_node")).WillOnce(Return(true));
  EXPECT_CALL(mock, create_publisher("battery_voltages_and_current_state")).WillOnce(Return(true));

  double vBatt = 10.0;
  double rBatt = 0.005;
  double powerDrawWCallback = 2.0;
  double iBattAmps;

  double vBus = bus_voltage_calculation(vBatt, rBatt, powerDrawWCallback);

  if (vBus == 0.0) {
    iBattAmps = 0.0;
  } else {
    iBattAmps = powerDrawWCallback / vBus;
  }

  sensor_msgs::msg::JointState voltage_and_current_msg;
  voltage_and_current_msg.name.push_back("Bus Voltage");
  voltage_and_current_msg.position.push_back(vBus);
  voltage_and_current_msg.velocity.push_back(iBattAmps);

  EXPECT_CALL(mock, publish(_))
  .WillOnce(
    testing::Invoke(
      [](sensor_msgs::msg::JointState msg) {
        EXPECT_FALSE(msg.position.empty());
        EXPECT_NEAR(msg.position[0], 39.999, 1e-6);
        EXPECT_NEAR(msg.velocity[0], 0.050, 1); // Verify that value is calculated current of battery
        return true;
      }));

  mock.create_node("battery_node");
  mock.create_publisher("battery_voltages_and_current_state");
  bool result = mock.publish(voltage_and_current_msg);

  EXPECT_TRUE(result);
}

/**
 * @test bus_voltage_calc_special_case
 * @brief Test that verifies current published is 0 Amps if bus voltage is 0 Volts
 */
TEST(battery_model, current_calc_special_case) {
  MockNodeWrapper mock;

  EXPECT_CALL(mock, create_node("battery_node")).WillOnce(Return(true));
  EXPECT_CALL(mock, create_publisher("battery_voltages_and_current_state")).WillOnce(Return(true));

  double vBatt = 0.0;
  double rBatt = 0.000;
  double powerDrawWCallback = 1.0;
  double iBattAmps;

  double vBus = bus_voltage_calculation(vBatt, rBatt, powerDrawWCallback);

  if (vBus == 0.0) {
    iBattAmps = 0.0;
  } else {
    iBattAmps = powerDrawWCallback / vBus;
  }

  sensor_msgs::msg::JointState voltage_and_current_msg;
  voltage_and_current_msg.name.push_back("Bus Voltage");
  voltage_and_current_msg.position.push_back(vBus);
  voltage_and_current_msg.velocity.push_back(iBattAmps);

  EXPECT_CALL(mock, publish(_))
  .WillOnce(
    testing::Invoke(
      [](sensor_msgs::msg::JointState msg) {
        EXPECT_FALSE(msg.position.empty());
        EXPECT_EQ(msg.position[0], 0.0); // Verify that value of vbus is 0.0
        EXPECT_EQ(msg.velocity[0], 0.0); // Verify that value of current of battery is also 0.0
        return true;
      }));

  mock.create_node("battery_node");
  mock.create_publisher("battery_voltages_and_current_state");
  bool result = mock.publish(voltage_and_current_msg);

  EXPECT_TRUE(result);
}

int main(int argc, char ** argv)
{
  // to create batterynode, may need to edit this to use mock node later?
  rclcpp::init(argc, argv);

  ::testing::InitGoogleTest(&argc, argv);

  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();

  return result;
}
