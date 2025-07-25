#include "generate_training_data/generate_stomp.hpp"
#include <rclcpp/rclcpp.hpp>

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);

  auto node = std::make_shared<generate_training_data::GenerateSTOMP>(
      "/root/ros2_ws/src/STOMP_path_planning_ROS2/data/task1", 5.0, options);
  

  // {x_min, x_max, y_min, y_max, z_min, z_max}
  //task1
  std::array<double, 6> start_range = {0.218, 0.415, -0.0767, 0.109, 0.0559, 0.192};
  std::array<double, 6> goal_range  = {-0.105, 0.115, -0.425, -0.231, 0.0151, 0.208};

  //task2
  //std::array<double, 6> start_range = {0.184, 0.397, -0.225, 0.144, 0.0481, 0.209};
  //std::array<double, 6> goal_range  = {-0.1, 0.2, 0.258, 0.444, 0.813, 0.913};

  node->move_to_sg(3, start_range, goal_range);
  node->save_times_csv();
  
  rclcpp::shutdown();
  return 0;
}
