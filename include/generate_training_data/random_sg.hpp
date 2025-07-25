#pragma once
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit_msgs/srv/get_position_ik.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

class RandomSG {
public:
  RandomSG(rclcpp::Node::SharedPtr node);
  std::tuple<double, double, double> generate_random_coordinates(const std::array<double, 6>& range);
  std::vector<double> inverse_kinematics(double x, double y, double z, const std::string& group);

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<moveit_msgs::srv::GetPositionIK>::SharedPtr ik_client_;
};
