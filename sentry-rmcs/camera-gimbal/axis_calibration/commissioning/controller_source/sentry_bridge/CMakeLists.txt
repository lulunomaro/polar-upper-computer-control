cmake_minimum_required(VERSION 3.16)
project(sentry_bridge)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 23)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sentry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# -----------------------------------------------------------------------------
# 找 librmcs。
# 上游没有 install(EXPORT)，所以先试 find_package，失败就手工找。
# 默认装在 /opt/librmcs（见 docker/Dockerfile）。
# -----------------------------------------------------------------------------
find_package(librmcs-sdk QUIET)

if(NOT librmcs-sdk_FOUND)
  set(LIBRMCS_ROOT "/opt/librmcs" CACHE PATH "librmcs 安装前缀")

  find_library(LIBRMCS_LIBRARY
    NAMES rmcs-sdk librmcs-sdk librmcs-sdk.a
    PATHS "${LIBRMCS_ROOT}/lib"
    REQUIRED)

  find_path(LIBRMCS_INCLUDE_DIR
    NAMES librmcs/board/c_board.hpp
    PATHS "${LIBRMCS_ROOT}/include"
    REQUIRED)

  add_library(librmcs-sdk SHARED IMPORTED)
  set_target_properties(librmcs-sdk PROPERTIES
    IMPORTED_LOCATION "${LIBRMCS_LIBRARY}"
    INTERFACE_INCLUDE_DIRECTORIES "${LIBRMCS_INCLUDE_DIR}")

  message(STATUS "librmcs: ${LIBRMCS_LIBRARY}")
  message(STATUS "librmcs include: ${LIBRMCS_INCLUDE_DIR}")
endif()

add_executable(sentry_bridge_node src/board_bridge_node.cpp)

target_include_directories(sentry_bridge_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)

ament_target_dependencies(sentry_bridge_node
  rclcpp
  sentry_msgs
  std_msgs)

target_link_libraries(sentry_bridge_node librmcs-sdk)

target_compile_options(sentry_bridge_node PRIVATE
  -Wall -Wextra -Wpedantic)

install(TARGETS sentry_bridge_node
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_dji_motor test/test_dji_motor.cpp)
  target_include_directories(test_dji_motor PRIVATE include)
  target_link_libraries(test_dji_motor librmcs-sdk)
  # 装进 install/ 这样 runtime 镜像里也带着，方便在车上跑
  install(TARGETS test_dji_motor DESTINATION lib/${PROJECT_NAME})
endif()

ament_package()