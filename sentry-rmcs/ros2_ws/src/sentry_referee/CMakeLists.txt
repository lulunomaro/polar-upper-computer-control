cmake_minimum_required(VERSION 3.16)
project(sentry_referee)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sentry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

set(deps rclcpp sentry_msgs std_msgs)

# 裁判系统协议（CRC + 流式解帧），两个节点共用
add_library(sentry_referee_protocol STATIC src/protocol.cpp)
target_include_directories(sentry_referee_protocol PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
set_target_properties(sentry_referee_protocol PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(referee_node src/referee_node.cpp)
ament_target_dependencies(referee_node ${deps})
target_link_libraries(referee_node sentry_referee_protocol)

add_executable(sentry_ui_node src/sentry_ui_node.cpp)
ament_target_dependencies(sentry_ui_node ${deps})
target_link_libraries(sentry_ui_node sentry_referee_protocol)

foreach(t referee_node sentry_ui_node)
  target_compile_options(${t} PRIVATE -Wall -Wextra -Wpedantic)
  install(TARGETS ${t} DESTINATION lib/${PROJECT_NAME})
endforeach()

install(TARGETS sentry_referee_protocol ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)

ament_export_include_directories(include)
ament_export_libraries(sentry_referee_protocol)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()