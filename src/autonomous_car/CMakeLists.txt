cmake_minimum_required(VERSION 3.8)
project(autonomous_car)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/ackermann_steering.py
  RENAME ackermann_steering
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/spawn_car.py
  RENAME spawn_car
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/spawn_car_ns.py
  RENAME spawn_car_ns
  DESTINATION lib/${PROJECT_NAME}
)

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
