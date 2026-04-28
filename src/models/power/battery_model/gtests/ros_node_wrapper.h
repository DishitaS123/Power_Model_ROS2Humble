#ifndef _ROS_NODE_WRAPPER_H_
#define _ROS_NODE_WRAPPER_H_

#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/subscription_base.hpp>
#include <sensor_msgs/msg/joint_state.h>

#include "node_wrapper_base.hpp"
#include "sensor_msgs/msg/detail/joint_state__struct.hpp"

class RosNodeWrapper: public NodeWrapperBase {

public:
  /**
   * @brief Create the ros node in a shared pointer
   *
   * @param name the name of the ros node
   *
   * @return true
   */
  bool create_node(std::string name) override
  {
    node_ptr = std::make_shared < rclcpp::Node > (name);
    return true;
  }

  /**
   * @brief Return a ptr to the  shared ptr to the ros node so it can be used in spin or other executors
   *
   * @return pointer to node as void*
   */
  void * get_node_ptr() override
  {
    return &node_ptr;
  }

  /**
   * @brief Create a joint state subscription to the specified topic name
   *
   * @param topic_name the name of the topic to subscribe to
   * @param callback the callback object to be called
   *
   * @return true
   */
  bool create_subscription(
    std::string topic_name,
    std::function < void(const sensor_msgs::msg::JointState) > callback) override
  {
    r_sub = this->node_ptr->create_subscription < sensor_msgs::msg::JointState > (
      topic_name, 10, callback);
    return true;
  }

  /**
   * @brief Make a publisher with the base publisher interface and return ptr to iface
   *
   * @param topic_name the name of the topic to publish to
   *
   * @return a pointer to the publisher interface object
   */
  bool create_publisher(std::string topic_name) override
  {
    r_pub = this->node_ptr->create_publisher < sensor_msgs::msg::JointState > (topic_name, 10);
    return true;
  }

  /**
   * @brief Pass the publish through to the created publisher object
   *
   * @param msg msg to publish
   *
   * @return true
   */
  bool publish(sensor_msgs::msg::JointState msg) override
  {
    r_pub->publish(msg);
    return true;
  }

private:
  std::shared_ptr < rclcpp::Node > node_ptr;
  rclcpp::Subscription < sensor_msgs::msg::JointState > ::SharedPtr r_sub;
  rclcpp::Publisher < sensor_msgs::msg::JointState > ::SharedPtr r_pub;

};

#endif
