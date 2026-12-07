cmake_minimum_required(VERSION 3.16)
project(sts3215_ros2)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(sts_servo_sdk REQUIRED)

add_executable(driver_node src/driver_node.cpp)
target_include_directories(driver_node PRIVATE include)
target_compile_options(driver_node PRIVATE -Wall -Wextra -Wpedantic -Werror)
target_link_libraries(driver_node
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
  ${diagnostic_msgs_TARGETS}
  sts_servo_sdk::sts_servo_sdk)

install(TARGETS driver_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_conversions test/test_conversions.cpp)
  target_include_directories(test_conversions PRIVATE include)
endif()

ament_package()
