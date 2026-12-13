cmake_minimum_required(VERSION 3.8)
project(dwb_clearance_critic)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(dwb_core REQUIRED)
find_package(dwb_msgs REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav_2d_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)

set(dependencies dwb_core dwb_msgs nav2_costmap_2d nav_2d_msgs pluginlib rclcpp)

add_library(${PROJECT_NAME} SHARED src/wall_clearance_critic.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
ament_target_dependencies(${PROJECT_NAME} ${dependencies})

pluginlib_export_plugin_description_file(dwb_core dwb_clearance_critic.xml)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(FILES dwb_clearance_critic.xml DESTINATION share/${PROJECT_NAME})

ament_export_dependencies(${dependencies})
ament_package()
