#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "battery.h"
#include "../faults/power_rails_node.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include <std_msgs/msg/int32.hpp> // change to joint state - int for demo purposes
#include "../faults/faults.h"

/**
 * Initializes battery node and handles functionality
 */
int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::executors::MultiThreadedExecutor executor;

  auto battery_node = std::make_shared<BatteryNode>();
  auto faults_node = std::make_shared<FaultsNode>();
  auto power_rails_node = std::make_shared<PowerRailsNode>();

  executor.add_node(faults_node);
  executor.add_node(battery_node);
  executor.add_node(power_rails_node);

  executor.spin();

  rclcpp::shutdown();

  return 0;
}
