cmake_minimum_required(VERSION 3.8)
project(ur10e_ability_hand_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(urdf REQUIRED)
find_package(xacro REQUIRED)
find_package(robot_state_publisher REQUIRED)
find_package(rviz2 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(geometry_msgs REQUIRED)

add_executable(moveit_control_node src/moveit_control_node.cpp)
ament_target_dependencies(moveit_control_node
  rclcpp
  moveit_ros_planning_interface
  geometry_msgs
)

add_executable(joint_state_reader src/joint_state_reader.cpp)
ament_target_dependencies(joint_state_reader 
  rclcpp 
  sensor_msgs
)

add_executable(move_to_config src/move_to_config.cpp)
ament_target_dependencies(move_to_config
  rclcpp
  moveit_ros_planning_interface
)

add_executable(hand_control_node src/hand_control_node.cpp)
ament_target_dependencies(hand_control_node 
  rclcpp 
  moveit_ros_planning_interface 
  geometry_msgs
)

add_executable(trajectory_control_node src/trajectory_control_node.cpp)
ament_target_dependencies(trajectory_control_node
  rclcpp
  moveit_ros_planning_interface
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(TARGETS
  move_to_config
  trajectory_control_node
  joint_state_reader
  moveit_control_node
  hand_control_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY urdf meshes launch rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()