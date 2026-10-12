cmake_minimum_required(VERSION 3.16)
project(sentry_control)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sentry_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)

set(deps rclcpp sentry_msgs rcl_interfaces)

add_executable(imu_ekf_node src/imu_ekf_node.cpp)
ament_target_dependencies(imu_ekf_node ${deps})
target_include_directories(imu_ekf_node PRIVATE include)

add_executable(chassis_controller_node src/chassis_controller_node.cpp)
ament_target_dependencies(chassis_controller_node ${deps})
target_include_directories(chassis_controller_node PRIVATE include)

add_executable(gimbal_controller_node src/gimbal_controller_node.cpp)
ament_target_dependencies(gimbal_controller_node ${deps})
target_include_directories(gimbal_controller_node PRIVATE include)

add_executable(shoot_controller_node src/shoot_controller_node.cpp)
ament_target_dependencies(shoot_controller_node ${deps})
target_include_directories(shoot_controller_node PRIVATE include)

foreach(t
    imu_ekf_node
    chassis_controller_node
    gimbal_controller_node
    shoot_controller_node)
  target_compile_options(${t} PRIVATE -Wall -Wextra -Wpedantic)
  install(TARGETS ${t} DESTINATION lib/${PROJECT_NAME})
endforeach()

install(DIRECTORY include/ DESTINATION include)

ament_export_include_directories(include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  # 单位闭环测试：需要 sentry_bridge 的 dji_motor.hpp（header-only）才能端到端验证。
  # sentry_bridge 没有导出 ament 接口，直接指兄弟包的 include 目录。
  ament_add_gtest(test_unit_chain test/test_unit_chain.cpp)
  target_include_directories(test_unit_chain PRIVATE
    include
    ${CMAKE_CURRENT_SOURCE_DIR}/../sentry_bridge/include)
  install(TARGETS test_unit_chain DESTINATION lib/${PROJECT_NAME})
  ament_add_gtest(test_imu_axis_map test/test_imu_axis_map.cpp)
  target_include_directories(test_imu_axis_map PRIVATE include)
  ament_add_gtest(test_velocity_filter test/test_velocity_filter.cpp)
  target_include_directories(test_velocity_filter PRIVATE include)
  ament_add_gtest(test_travel_velocity test/test_travel_velocity.cpp)
  target_include_directories(test_travel_velocity PRIVATE include)
endif()

ament_package()
