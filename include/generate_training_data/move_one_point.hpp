#pragma once
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>

class MoveOnePoint {
public:
  MoveOnePoint(rclcpp::Node::SharedPtr node);
  void move_to_point(const std::vector<double>& joint_values);

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Client<control_msgs::action::FollowJointTrajectory>::SharedPtr client_;
};
