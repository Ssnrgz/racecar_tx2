cmake_minimum_required(VERSION 3.16)
project(racecar_autonomy VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(visualization_msgs REQUIRED)

# Pure C++ core library (no ROS runtime dependency for fast unit testing)
add_library(racecar_autonomy_core STATIC
  src/waypoint_loader.cpp
)
target_include_directories(racecar_autonomy_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_options(racecar_autonomy_core PRIVATE -Wall -Wextra -Wpedantic)

# ROS 2 Circuit Runner executable
add_executable(circuit_runner
  src/circuit_runner_node.cpp
  src/circuit_runner_main.cpp
)
target_link_libraries(circuit_runner racecar_autonomy_core)
target_compile_options(circuit_runner PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(circuit_runner
  geometry_msgs
  nav2_msgs
  rclcpp
  rclcpp_action
  std_msgs
  std_srvs
  visualization_msgs
)

install(TARGETS circuit_runner
  DESTINATION lib/${PROJECT_NAME}
)

# ROS 2 2-Lap Stop + Park Mission Runner executable
add_executable(mission_runner
  src/mission_runner_node.cpp
  src/mission_runner_main.cpp
)
target_link_libraries(mission_runner racecar_autonomy_core)
target_compile_options(mission_runner PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(mission_runner
  geometry_msgs
  nav2_msgs
  rclcpp
  rclcpp_action
  std_msgs
  std_srvs
  visualization_msgs
)

install(TARGETS mission_runner
  DESTINATION lib/${PROJECT_NAME}
)

# Fast C++17 LaserScan rear-body filter (/scan -> /scan_filtered)
add_executable(scan_filter
  src/scan_filter_node.cpp
)
target_compile_options(scan_filter PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(scan_filter
  rclcpp
  sensor_msgs
)
install(TARGETS scan_filter
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include
)
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)
install(FILES README.md
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_waypoint_loader test/test_waypoint_loader.cpp)
  target_link_libraries(test_waypoint_loader racecar_autonomy_core)
  target_compile_options(test_waypoint_loader PRIVATE -Wall -Wextra -Wpedantic)
endif()

ament_package()
