cmake_minimum_required(VERSION 3.8)
project(group11_assignment_2)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(action_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(control_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_executable(manipulator_node scripts/manipulator_node.cpp)
ament_target_dependencies(manipulator_node
  rclcpp
  rclcpp_action
  moveit_ros_planning_interface
  geometry_msgs
  control_msgs
  std_srvs
)

target_link_libraries(manipulator_node
  ${PROJECT_NAME}__rosidl_typesupport_cpp
)

install(TARGETS manipulator_node
  DESTINATION lib/${PROJECT_NAME}
)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/MoveAndGrasp.action"
  "srv/GetCubePositions.srv"
  DEPENDENCIES geometry_msgs action_msgs
)

install(PROGRAMS
  scripts/brainNode.py
  scripts/visionNode.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()