cmake_minimum_required(VERSION 3.8)
project(autonomous_car)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

# Install Python scripts directly (no Python package folder needed)
install(PROGRAMS
  scripts/ackermann_steering.py
  scripts/aeb_node.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install all resource directories
install(DIRECTORY
  urdf
  meshes
  config
  worlds
  launch
  rviz
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
