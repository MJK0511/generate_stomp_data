cmake_minimum_required(VERSION 3.22)
project(generate_training_data)

# C++ 표준 설정
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 필요한 ROS 2 패키지 찾기
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(control_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)

# include 디렉토리 설정
include_directories(include)

# 🔧 실행 파일 1: main
add_executable(main
  src/main.cpp
  src/generate_stomp.cpp
)
ament_target_dependencies(main
  rclcpp
  rclcpp_action
  moveit_ros_planning_interface
  control_msgs
  trajectory_msgs
  moveit_msgs
)

# 🔧 실행 파일 2: move_one_point
add_executable(move_one_point
  src/move_one_point.cpp
)
ament_target_dependencies(move_one_point
  rclcpp
  rclcpp_action
  control_msgs
  trajectory_msgs
)

# 🔧 실행 파일 설치
install(TARGETS
  main
  move_one_point
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
