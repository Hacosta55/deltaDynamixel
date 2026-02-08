#ifndef READ_WRITE_NODE_HPP_
#define READ_WRITE_NODE_HPP_

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/vector3.hpp"

class ReadWriteNode : public rclcpp::Node
{
public:
  ReadWriteNode();
  ~ReadWriteNode();

private:
  rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr set_position_subscriber_;
};

#endif
