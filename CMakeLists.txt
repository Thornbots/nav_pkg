cmake_minimum_required(VERSION 3.8)
project(thornbots_nav)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(nav2_lifecycle_manager REQUIRED)
find_package(nav2_planner REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(dji_serial_bridge REQUIRED)

thornbots_rust_nodes(NODES waypoint_nav)

add_executable(nav2_planner_host src/nav2_planner_host.cpp)
ament_target_dependencies(nav2_planner_host
  rclcpp geometry_msgs lifecycle_msgs nav2_lifecycle_manager nav2_planner tf2_ros)

install(TARGETS nav2_planner_host DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/hold_test.sh DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(thornbots_nav_pytest test TIMEOUT 240
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    ENV "PYTEST_ADDOPTS=-p no:anyio")
endif()

ament_package()
