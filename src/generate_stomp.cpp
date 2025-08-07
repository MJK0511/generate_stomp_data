#include "generate_training_data/generate_stomp.hpp"
#include <rclcpp/parameter_client.hpp>
#include <moveit/robot_state/conversions.h>
#include <moveit/move_group_interface/move_group_interface.h>
#include <chrono>
#include <fstream>
#include <random>


using namespace std::chrono_literals;

namespace generate_training_data
{

GenerateSTOMP::GenerateSTOMP(const std::string &default_folder, double planning_time, const rclcpp::NodeOptions& options)
    : Node("generate_stomp", options),
      default_folder_(default_folder)
{
  joint_names_ = {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};

  // MoveGroupInterface를 위한 노드 생성
  rclcpp::NodeOptions mg_options;
  mg_options.allow_undeclared_parameters(true);
  mg_options.automatically_declare_parameters_from_overrides(true);

  move_group_node_ = rclcpp::Node::make_shared("move_group_interface_client", mg_options);

  // move_group에서 파라미터 클라이언트로 robot_description 가져오기
  auto param_client = std::make_shared<rclcpp::SyncParametersClient>(this, "/move_group");

  while (!param_client->wait_for_service(1s)) {
    RCLCPP_INFO(this->get_logger(), "🔄 Waiting for /move_group parameter service...");
  }

  std::string urdf, srdf;
  try {
    urdf = param_client->get_parameter<std::string>("robot_description");
    srdf = param_client->get_parameter<std::string>("robot_description_semantic");
  } catch (const std::exception& e) {
    RCLCPP_FATAL(this->get_logger(), "❌ /move_group에서 robot_description 파라미터를 가져오는 데 실패했습니다: %s", e.what());
    throw std::runtime_error("robot_description parameters missing");
  }

  move_group_node_->declare_parameter("robot_description", urdf);
  move_group_node_->declare_parameter("robot_description_semantic", srdf);
  move_group_node_->declare_parameter("default_planning_pipeline", "stomp");

  // MoveGroupInterface 생성
  move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(move_group_node_, "xarm6");
  move_group_->setPlanningTime(planning_time);

  // pipelineとplanner_idの両方を明示
  move_group_->setPlanningPipelineId("stomp");
  move_group_->setPlannerId("STOMP");

  // executor 등록 및 백그라운드 spin 시작
  executor_.add_node(move_group_node_);
  std::thread([this]() { executor_.spin(); }).detach();

  // IK 및 Trajectory 액션 클라이언트
  ik_client_ = this->create_client<moveit_msgs::srv::GetPositionIK>("/compute_ik");
  traj_client_ = rclcpp_action::create_client<control_msgs::action::FollowJointTrajectory>(
      this, "/xarm6_traj_controller/follow_joint_trajectory");

  while (!ik_client_->wait_for_service(1s))
    RCLCPP_INFO(this->get_logger(), "Waiting for /compute_ik service...");

  while (!traj_client_->wait_for_action_server(1s))
    RCLCPP_INFO(this->get_logger(), "Waiting for trajectory action server...");
}

void GenerateSTOMP::move_to_sg(int count, const std::array<double, 6> &start_range, const std::array<double, 6> &goal_range)
{
  std::random_device rd;
  std::mt19937 gen(rd());

  for (int i = 0; i < count; ++i)
  {
    RCLCPP_INFO(this->get_logger(), "Processing: %d", i);

    std::vector<double> start_joints, goal_joints;

    while (true)
    {
      auto xyz = generate_random_coordinates(gen, start_range);
      if (compute_ik(xyz[0], xyz[1], xyz[2], start_joints))
        break;
      RCLCPP_WARN(this->get_logger(), "Start IK failed, retrying...");
    }

    while (true)
    {
      auto xyz = generate_random_coordinates(gen, goal_range);
      if (compute_ik(xyz[0], xyz[1], xyz[2], goal_joints))
        break;
      RCLCPP_WARN(this->get_logger(), "Goal IK failed, retrying...");
    }

    move_to_point(start_joints);

    move_group_->setJointValueTarget(goal_joints);
    auto start_time = std::chrono::steady_clock::now();
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    auto success = (move_group_->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);
    auto end_time = std::chrono::steady_clock::now();

    std::chrono::duration<double> elapsed = end_time - start_time;
    planning_times_.push_back({i, elapsed.count()});
    
    
    std::string filename = default_folder_ + "/Configuration/originpath/path_" + std::to_string(i) + ".txt";
    
    std::ofstream out(filename);
    if (out.is_open())
    {
      for (const auto &pt : plan.trajectory_.joint_trajectory.points)
      {
        for (double pos : pt.positions)
          out << pos << " ";
        out << "\n";
      }
      out.close();
    }
  }
}

void GenerateSTOMP::save_times_csv()
{
  std::string csv_file = default_folder_ + "/csv/time_RRT_test.csv";
  std::ofstream file(csv_file);
  if (file.is_open())
  {
    file << "count,planning_time\n";
    for (const auto &[count, time] : planning_times_)
      file << count << "," << time << "\n";
    file.close();
  }
  RCLCPP_INFO(this->get_logger(), "Times saved to %s", csv_file.c_str());
}

std::vector<double> GenerateSTOMP::generate_random_coordinates(std::mt19937 &gen, const std::array<double, 6> &range)
{
  std::uniform_real_distribution<double> dist_x(range[0], range[1]);
  std::uniform_real_distribution<double> dist_y(range[2], range[3]);
  std::uniform_real_distribution<double> dist_z(range[4], range[5]);
  return {dist_x(gen), dist_y(gen), dist_z(gen)};
}

bool GenerateSTOMP::compute_ik(double x, double y, double z, std::vector<double> &joint_values)
{
  auto request = std::make_shared<moveit_msgs::srv::GetPositionIK::Request>();
  request->ik_request.group_name = "xarm6";
  request->ik_request.pose_stamped.header.frame_id = move_group_->getPlanningFrame();
  request->ik_request.pose_stamped.pose.position.x = x;
  request->ik_request.pose_stamped.pose.position.y = y;
  request->ik_request.pose_stamped.pose.position.z = z;
  request->ik_request.pose_stamped.pose.orientation.x = 0;
  request->ik_request.pose_stamped.pose.orientation.y = -0.9;
  request->ik_request.pose_stamped.pose.orientation.z = 0;
  request->ik_request.pose_stamped.pose.orientation.w = 0;
  request->ik_request.timeout.sec = 3;

  moveit::core::RobotStatePtr current_state = move_group_->getCurrentState(10);
  moveit_msgs::msg::RobotState state_msg;
  moveit::core::robotStateToRobotStateMsg(*current_state, state_msg);
  request->ik_request.robot_state = state_msg;

  auto result_future = ik_client_->async_send_request(request);
  if (rclcpp::spin_until_future_complete(this->get_node_base_interface(), result_future) !=
      rclcpp::FutureReturnCode::SUCCESS)
    return false;

  auto response = result_future.get();
  if (response->error_code.val != response->error_code.SUCCESS)
    return false;

  joint_values.clear();
  for (const auto &joint : joint_names_)
  {
    auto it = std::find(response->solution.joint_state.name.begin(),
                        response->solution.joint_state.name.end(), joint);
    if (it != response->solution.joint_state.name.end())
    {
      auto idx = std::distance(response->solution.joint_state.name.begin(), it);
      joint_values.push_back(response->solution.joint_state.position[idx]);
    }
  }
  return joint_values.size() == joint_names_.size();
}

void GenerateSTOMP::move_to_point(const std::vector<double> &goal_positions)
{
  trajectory_msgs::msg::JointTrajectory traj;
  traj.joint_names = joint_names_;

  for (int i = 0; i < 3; ++i)
  {
    trajectory_msgs::msg::JointTrajectoryPoint pt;
    pt.positions = goal_positions;
    pt.time_from_start = rclcpp::Duration::from_seconds((i + 1) * 1.0);
    traj.points.push_back(pt);
  }

  control_msgs::action::FollowJointTrajectory::Goal goal;
  goal.trajectory = traj;

  auto send_goal_options = rclcpp_action::Client<control_msgs::action::FollowJointTrajectory>::SendGoalOptions();
  auto future_goal_handle = traj_client_->async_send_goal(goal, send_goal_options);

  if (rclcpp::spin_until_future_complete(this->get_node_base_interface(), future_goal_handle) !=
      rclcpp::FutureReturnCode::SUCCESS)
  {
    RCLCPP_ERROR(this->get_logger(), "Failed to send goal");
    return;
  }

  auto goal_handle = future_goal_handle.get();
  if (!goal_handle)
  {
    RCLCPP_ERROR(this->get_logger(), "Goal was rejected");
    return;
  }

  auto result_future = traj_client_->async_get_result(goal_handle);
  if (rclcpp::spin_until_future_complete(this->get_node_base_interface(), result_future) !=
      rclcpp::FutureReturnCode::SUCCESS)
  {
    RCLCPP_ERROR(this->get_logger(), "Failed to get result");
    return;
  }

  auto result = result_future.get();
  if (result.code == rclcpp_action::ResultCode::SUCCEEDED)
    RCLCPP_INFO(this->get_logger(), "Motion succeeded.");
  else
    RCLCPP_WARN(this->get_logger(), "Motion failed.");
}

}  // namespace generate_training_data
