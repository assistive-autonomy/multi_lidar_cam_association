cmake_minimum_required(VERSION 3.16)
project(multi_lidar_cam_association)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/AssociationEntry.msg"
  "msg/AssociationGroup.msg"
  DEPENDENCIES builtin_interfaces std_msgs
)

add_executable(associate_bag
  src/associate_bag.cpp
)

target_include_directories(associate_bag PRIVATE include)
ament_target_dependencies(associate_bag
  ament_index_cpp
  rclcpp
  rosbag2_cpp
  rosbag2_storage
  sensor_msgs
  std_msgs
)
target_link_libraries(associate_bag yaml-cpp)

rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(associate_bag "${cpp_typesupport_target}")

install(TARGETS associate_bag
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
