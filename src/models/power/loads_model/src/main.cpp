#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "loads.h"
#include "test_load_node.h"
#include "solar.h"

#include "rclcpp/rclcpp.hpp"

/**
 * Initializes load publisher node and handles functionality
 */
int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  // concurrently run two nodes in one main
  // initialize both load and test load nodes
  auto test_load_node = std::make_shared<TestLoadNode>();
  auto load_publisher_node = std::make_shared<LoadPublisher>();

  // only needs to start the `loads` executable
  auto solar_publisher_node = std::make_shared<SolarPublisher>();

  // check if we are using simulated loads from launch file
  auto temp_node = std::make_shared<rclcpp::Node>("temp_node");
  temp_node->declare_parameter("use_simulated_loads", false);
  bool use_simulated_loads = temp_node->get_parameter("use_simulated_loads").as_bool();


  // way i found on the internet https://docs.ros2.org/dashing/api/rclcpp/classrclcpp_1_1executors_1_1MultiThreadedExecutor.html st we can run both nodes simulataneously in this one mian function
  rclcpp::executors::MultiThreadedExecutor executor;
  if (use_simulated_loads) {
    executor.add_node(test_load_node);
  }

  executor.add_node(solar_publisher_node);
  executor.add_node(load_publisher_node);
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
