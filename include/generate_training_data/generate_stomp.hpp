#pragma once

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>
#include <moveit_msgs/srv/get_position_ik.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <string>
#include <array>
#include <vector>
#include <utility>
#include <random>
namespace generate_training_data
{
class GenerateSTOMP
  : public rclcpp::Node,
    public std::enable_shared_from_this<GenerateSTOMP>
{
public:
  using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;

  GenerateSTOMP(const std::string &default_folder, double planning_time, const rclcpp::NodeOptions& options);

  void move_to_sg(int count, const std::array<double, 6> &start_range, const std::array<double, 6> &goal_range);
  void save_times_csv();

private:
  std::string default_folder_;
  rclcpp::Node::SharedPtr move_group_node_;
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::vector<std::string> joint_names_;
  rclcpp::Client<moveit_msgs::srv::GetPositionIK>::SharedPtr ik_client_;
  rclcpp_action::Client<FollowJointTrajectory>::SharedPtr traj_client_;
  std::vector<std::pair<int, double>> planning_times_;

  std::vector<double> generate_random_coordinates(std::mt19937 &gen, const std::array<double, 6> &range);
  bool compute_ik(double x, double y, double z, std::vector<double> &joint_values);
  void move_to_point(const std::vector<double> &goal_positions);
};
}