cmake_minimum_required(VERSION 3.8)
project(mg400_flange_ik)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(mg400_common REQUIRED)
find_package(mg400_interface REQUIRED)
find_package(mg400_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(flange_ik_service src/flange_ik_service.cpp)

ament_target_dependencies(
  flange_ik_service
  geometry_msgs
  mg400_common
  mg400_interface
  mg400_msgs
  rclcpp
  sensor_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
)

install(
  TARGETS flange_ik_service
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
