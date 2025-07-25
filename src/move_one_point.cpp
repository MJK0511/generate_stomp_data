#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>
#include <memory>
#include <string>
#include <vector>

class MoveOnePoint : public rclcpp::Node
{
public:
  using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
  using GoalHandle = rclcpp_action::ClientGoalHandle<FollowJointTrajectory>;

  MoveOnePoint()
  : Node("xarm6_move_one_point")
  {
    joint_names_ = {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};

    traj_client_ = rclcpp_action::create_client<FollowJointTrajectory>(
      this, "/xarm6_traj_controller/follow_joint_trajectory");

    // Wait for server
    while (!traj_client_->wait_for_action_server(std::chrono::seconds(1)))
    {
      RCLCPP_INFO(this->get_logger(), "Waiting for action server...");
    }

    // Example goal positions
    std::vector<double> goal_positions = {0.2524666986781493, -0.6188471550762134, -0.40597712494648136,
                                          -0.24351973994673062, 1.1285115285626344, -2.7927522001679246};

    move_to_point(goal_positions);
  }

  void move_to_point(const std::vector<double>& goal_positions)
  {
    trajectory_msgs::msg::JointTrajectory traj;
    traj.joint_names = joint_names_;

    int num_waypoints = 3;
    double duration_per_waypoint = 1.0;

    for (int i = 0; i < num_waypoints; ++i)
    {
      trajectory_msgs::msg::JointTrajectoryPoint pt;
      pt.positions = goal_positions;
      pt.time_from_start = rclcpp::Duration::from_seconds((i + 1) * duration_per_waypoint);
      traj.points.push_back(pt);
    }

    auto goal_msg = FollowJointTrajectory::Goal();
    goal_msg.trajectory = traj;

    auto send_goal_options = rclcpp_action::Client<FollowJointTrajectory>::SendGoalOptions();
    send_goal_options.result_callback = [this](const GoalHandle::WrappedResult & result) {
      if (result.code == rclcpp_action::ResultCode::SUCCEEDED)
      {
        RCLCPP_INFO(this->get_logger(), "✅ Trajectory execution succeeded.");
      }
      else
      {
        RCLCPP_ERROR(this->get_logger(), "❌ Trajectory execution failed.");
      }
    };

    traj_client_->async_send_goal(goal_msg, send_goal_options);
  }

private:
  std::vector<std::string> joint_names_;
  rclcpp_action::Client<FollowJointTrajectory>::SharedPtr traj_client_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MoveOnePoint>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
