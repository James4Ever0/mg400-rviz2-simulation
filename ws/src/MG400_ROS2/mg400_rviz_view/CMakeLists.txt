cmake_minimum_required(VERSION 3.8)
project(mg400_rviz_view)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(rviz_rendering REQUIRED)
find_package(pluginlib REQUIRED)
find_package(mg400_msgs REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)

add_library(mg400_rviz_view SHARED
  src/view_publisher_panel.cpp
)

target_compile_features(mg400_rviz_view PUBLIC cxx_std_17)
target_include_directories(mg400_rviz_view PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(mg400_rviz_view
  rclcpp
  rviz_common
  rviz_rendering
  pluginlib
  mg400_msgs
)
target_link_libraries(mg400_rviz_view Qt5::Widgets)

install(TARGETS mg400_rviz_view
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)

pluginlib_export_plugin_description_file(rviz_common plugins_description.xml)

ament_export_include_directories(include)
ament_export_libraries(mg400_rviz_view)
ament_export_dependencies(rclcpp rviz_common rviz_rendering pluginlib mg400_msgs)
ament_package()
