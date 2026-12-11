cmake_minimum_required(VERSION 3.16)
project(robot7dof_scene_tools LANGUAGES C CXX)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/ComputeDistances.srv"
  "srv/CheckStates.srv"
  DEPENDENCIES geometry_msgs)
rosidl_get_typesupport_target(srv_target ${PROJECT_NAME} "rosidl_typesupport_cpp")

add_executable(scene_tools src/scene_tools.cpp)
target_link_libraries(scene_tools "${srv_target}")
ament_target_dependencies(scene_tools rclcpp geometry_msgs moveit_core moveit_ros_planning)
install(TARGETS scene_tools DESTINATION lib/${PROJECT_NAME})

ament_export_dependencies(rosidl_default_runtime)
ament_package()
