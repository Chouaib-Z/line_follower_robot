cmake_minimum_required(VERSION 3.8)
project(line_follower_robot)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find packages
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# Install Python package (folder must be named exactly line_follower_robot/)
ament_python_install_package(${PROJECT_NAME})

# Install Python scripts as executable nodes
install(PROGRAMS line_follower_robot/line_follower_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME line_follower_node)
install(PROGRAMS line_follower_robot/camera_debug_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME camera_debug_node)

# Install resource folders into the share directory
install(DIRECTORY launch/   DESTINATION share/${PROJECT_NAME}/launch)
install(DIRECTORY config/   DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY urdf/     DESTINATION share/${PROJECT_NAME}/urdf)
install(DIRECTORY worlds/   DESTINATION share/${PROJECT_NAME}/worlds)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
