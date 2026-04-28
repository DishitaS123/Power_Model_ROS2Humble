#ifndef _NODE_WRAPPER_BASE_H_
#define _NODE_WRAPPER_BASE_H_

#include "sensor_msgs/msg/detail/joint_state__struct.hpp"
#include <functional>
#include <string>
#include <sensor_msgs/msg/joint_state.hpp>

class NodeWrapperBase {
public:
  /**
   * @brief Creates a node with the given name
   *
   * @param name Name of the node
   *
   * @return true on success
   */
  virtual bool create_node(std::string name) = 0;

  /**
   * @brief Return a pointer to the underlying node. void* to be generic
   *
   * @return a void* ptr that points to a rclcpp::Node during regular use
   */
  virtual void * get_node_ptr() = 0;

  /**
   * @brief creates a subscription with the given parameters, registers the callback function
   *
   * @param topic_name
   *
   * @return
   */
  virtual bool create_subscription(
    std::string topic_name,
    std::function < void(const sensor_msgs::msg::JointState) > callback) = 0;

  /**
   * @brief Creates a publisher with the given topic name
   *
   * @param topic_name
   *
   * @return true
   */
  virtual bool create_publisher(std::string topic_name) = 0;

  /**
   * @brief Publish from the created publisher
   *
   * @param sensor_msgs::msg::JointState
   *
   * @return true
   */
  virtual bool publish(sensor_msgs::msg::JointState msg) = 0;

};


#endif
