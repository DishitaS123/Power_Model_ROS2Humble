#include "sim_time_publisher.h"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto simtime = std::make_shared<SimTimePublisher>();
  rclcpp::spin(simtime);
  rclcpp::shutdown();

  return 0;
}
