cmake_minimum_required(VERSION 3.16)
project(ros2_nav_fusion_sitl VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(BUILD_TESTS "Build unit and SITL integration tests" ON)
option(BUILD_BENCH "Build SITL latency and drift benchmark" ON)
option(BUILD_ROS2_NODE "Build ROS 2 rclcpp node wrapper" OFF)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

add_library(nav_core STATIC
  src/ekf.cpp
  src/planner.cpp
  src/sitl.cpp
)

target_include_directories(nav_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

if(BUILD_TESTS)
  enable_testing()

  add_executable(test_ekf tests/test_ekf.cpp)
  target_link_libraries(test_ekf PRIVATE nav_core)
  add_test(NAME test_ekf COMMAND test_ekf)

  add_executable(test_planner tests/test_planner.cpp)
  target_link_libraries(test_planner PRIVATE nav_core)
  add_test(NAME test_planner COMMAND test_planner)

  add_executable(test_sitl_integration tests/test_sitl_integration.cpp)
  target_link_libraries(test_sitl_integration PRIVATE nav_core)
  add_test(NAME test_sitl_integration COMMAND test_sitl_integration)
endif()

if(BUILD_BENCH)
  add_executable(sitl_benchmark bench/sitl_benchmark.cpp)
  target_link_libraries(sitl_benchmark PRIVATE nav_core)
endif()

if(BUILD_ROS2_NODE)
  find_package(ament_cmake REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(nav_msgs REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(geometry_msgs REQUIRED)

  add_executable(nav_fusion_node ros2_node/nav_fusion_node.cpp)
  target_link_libraries(nav_fusion_node PRIVATE nav_core)
  ament_target_dependencies(nav_fusion_node
    rclcpp
    nav_msgs
    sensor_msgs
    geometry_msgs
  )

  install(TARGETS nav_fusion_node DESTINATION lib/${PROJECT_NAME})
  ament_package()
endif()
