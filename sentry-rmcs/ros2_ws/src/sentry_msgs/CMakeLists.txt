cmake_minimum_required(VERSION 3.16)
project(sentry_msgs)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

set(msg_files
  "msg/Attitude.msg"
  "msg/BoardStatus.msg"
  "msg/ChassisState.msg"
  "msg/DjiMotorState.msg"
  "msg/DjiMotorStateArray.msg"
  "msg/GimbalState.msg"
  "msg/ImuSample.msg"
  "msg/LoopResponse.msg"
  "msg/LoopSignal.msg"
  "msg/MotorCommand.msg"
  "msg/MotorCommandArray.msg"
  "msg/RefereeStatus.msg"
  "msg/RemoteControl.msg"
  "msg/SentryCommand.msg"
  "msg/ShootState.msg"
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()