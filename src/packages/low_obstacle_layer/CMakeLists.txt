cmake_minimum_required(VERSION 3.8)
project(low_obstacle_layer)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# The costmap layer
add_library(${PROJECT_NAME} SHARED src/low_obstacle_layer.cpp src/low_obstacles.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
ament_target_dependencies(${PROJECT_NAME}
  geometry_msgs nav2_costmap_2d pluginlib rclcpp rclcpp_lifecycle sensor_msgs tf2 tf2_geometry_msgs tf2_ros)
pluginlib_export_plugin_description_file(nav2_costmap_2d low_obstacle_layer.xml)

# The node in the camera's container
add_library(depth_reducer SHARED src/depth_reducer.cpp src/low_obstacles.cpp)
target_include_directories(depth_reducer PRIVATE include)
target_compile_features(depth_reducer PUBLIC cxx_std_17)
ament_target_dependencies(depth_reducer rclcpp rclcpp_components sensor_msgs tf2)
rclcpp_components_register_node(depth_reducer
  PLUGIN "low_obstacle_layer::DepthReducer" EXECUTABLE depth_reducer_node)

install(TARGETS ${PROJECT_NAME} depth_reducer
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(FILES low_obstacle_layer.xml DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_low_obstacles test/test_low_obstacles.cpp src/low_obstacles.cpp)
  target_include_directories(test_low_obstacles PRIVATE include)
  ament_target_dependencies(test_low_obstacles tf2)
endif()

ament_package()
