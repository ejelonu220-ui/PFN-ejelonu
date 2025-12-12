cmake_minimum_required(VERSION 3.8)
project(potential_field_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav2_core REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_util REQUIRED)
find_package(pluginlib REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)

# Build the plugin library
add_library(potential_field_controller_plugin SHARED
  src/potential_field_controller.cpp
)

# --- ADD THIS BLOCK HERE ---
target_include_directories(potential_field_controller_plugin PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
# ---------------------------

ament_target_dependencies(potential_field_controller_plugin 
  rclcpp 
  nav2_core 
  geometry_msgs 
  nav_msgs 
  nav2_util 
  pluginlib 
  nav2_costmap_2d 
  tf2 
  tf2_geometry_msgs
)

# Install the plugin and its header
install(TARGETS potential_field_controller_plugin
  EXPORT potential_field_controller
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib
)

install(DIRECTORY include/
  DESTINATION include
)

# Install the plugin XML file
install(FILES plugins/potential_field_controller_plugin.xml
  DESTINATION share/${PROJECT_NAME}/plugins
)

# Export the plugin description file (Verify this line is the CORRECT one we discussed)
pluginlib_export_plugin_description_file(nav2_core plugins/potential_field_controller_plugin.xml)

ament_export_targets(potential_field_controller HAS_LIBRARY_TARGET)
ament_export_dependencies(
  rclcpp 
  nav2_core 
  geometry_msgs 
  nav_msgs 
  nav2_util 
  pluginlib 
  nav2_costmap_2d 
  tf2 
  tf2_geometry_msgs
)

ament_package()