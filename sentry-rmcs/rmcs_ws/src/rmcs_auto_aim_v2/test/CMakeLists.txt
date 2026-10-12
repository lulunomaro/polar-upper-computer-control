cmake_minimum_required(VERSION 3.22)
project(rmcs_auto_aim_v2_tests)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(RMCS_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/..")
set(RMCS_SRC_DIR "${RMCS_SOURCE_DIR}/src")

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_gtest REQUIRED)
find_package(rclcpp REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rmcs_msgs REQUIRED)

find_package(yaml-cpp REQUIRED)
find_package(OpenVINO REQUIRED)
find_package(OpenCV 4.5 REQUIRED)

include_directories(
    ${RMCS_SRC_DIR}
    ${hikcamera_INCLUDE_DIRS}
    ${rclcpp_INCLUDE_DIRS}
    ${visualization_msgs_INCLUDE_DIRS}
    ${geometry_msgs_INCLUDE_DIRS}
    ${rmcs_msgs_INCLUDE_DIRS}
    ${OpenCV_INCLUDE_DIRS}
)

set(TEST_DIR ${CMAKE_CURRENT_SOURCE_DIR})

# Duck
ament_add_gtest(
    test_duck_type
    ${TEST_DIR}/duck_type.cpp
)

# Serializable
ament_add_gtest(
    test_serializable
    ${TEST_DIR}/serializable.cpp
)
target_link_libraries(
    test_serializable
    rclcpp::rclcpp
    yaml-cpp::yaml-cpp
)

# Interprocess
ament_add_gtest(
    test_interprocess
    ${TEST_DIR}/interprocess.cpp
)

# Model Infer
ament_add_gtest(
    test_model_infer
    ${TEST_DIR}/model_infer.cpp
    ${RMCS_SRC_DIR}/module/detector/armor_detection.cpp
)
target_link_libraries(
    test_model_infer
    yaml-cpp::yaml-cpp
    openvino::runtime
    ${OpenCV_LIBRARIES}
)

# Device Id
ament_add_gtest(
    test_device_id
    ${TEST_DIR}/device_id.cpp
)

# Solve pnp
ament_add_gtest(
    test_solve_pnp
    ${TEST_DIR}/solve_pnp.cpp
    ${RMCS_SRC_DIR}/utility/math/solve_pnp/pnp_solution.cpp
    ${RMCS_SRC_DIR}/utility/math/solve_pnp/yaw_optimizer.cpp
    ${RMCS_SRC_DIR}/utility/math/reprojection.cpp
    ${RMCS_SRC_DIR}/utility/math/camera.cpp
    ${RMCS_SRC_DIR}/module/detector/armor_detection.cpp
)
ament_target_dependencies(
    test_solve_pnp
    rclcpp
    visualization_msgs
    geometry_msgs
)
target_link_libraries(
    test_solve_pnp
    ${OpenCV_LIBRARIES}
    openvino::runtime
    yaml-cpp::yaml-cpp
)

# Static TF
ament_add_gtest(
    test_static_tf
    ${TEST_DIR}/static_tf.cpp
    ${RMCS_SRC_DIR}/utility/panic.cpp
)
target_link_libraries(
    test_static_tf
    yaml-cpp::yaml-cpp
)

# Transform Communication
ament_add_gtest(
    test_transform_communication
    ${TEST_DIR}/transform_communication.cpp
)

# Repeat
ament_add_gtest(
    test_repeat
    ${TEST_DIR}/repeat.cpp
)

# Rune
# ament_add_gtest(
#     test_rune
#     ${TEST_DIR}/rune.cpp
#     ${RMCS_SRC_DIR}/module/detector/rune.cpp
# )
# target_link_libraries(
#     test_rune
#     ${OpenCV_LIBRARIES}
# )

# Output-safety regression test uses the real fire/trajectory/evaluator code.
add_executable(
    test_control_safety
    ${TEST_DIR}/control_safety_test.cpp
    ${RMCS_SRC_DIR}/kernel/fire_control.cpp
    ${RMCS_SRC_DIR}/module/fire_control/shoot_evaluator.cpp
    ${RMCS_SRC_DIR}/module/fire_control/trajectory_solution.cpp
    ${RMCS_SRC_DIR}/utility/logging/printer.cpp
)
target_link_libraries(
    test_control_safety
    rclcpp::rclcpp
    yaml-cpp::yaml-cpp
)
add_test(NAME test_control_safety COMMAND test_control_safety)

# High-speed degraded aiming must still check actual gimbal alignment.
add_executable(
    test_degraded_alignment
    ${TEST_DIR}/degraded_alignment_test.cpp
    ${RMCS_SRC_DIR}/kernel/fire_control.cpp
    ${RMCS_SRC_DIR}/module/fire_control/shoot_evaluator.cpp
    ${RMCS_SRC_DIR}/module/fire_control/trajectory_solution.cpp
    ${RMCS_SRC_DIR}/utility/logging/printer.cpp
)
target_link_libraries(
    test_degraded_alignment
    rclcpp::rclcpp
    yaml-cpp::yaml-cpp
)
add_test(NAME test_degraded_alignment COMMAND test_degraded_alignment --expect-safe)

# These tests use isolated fixtures; never change the deployment mode file.
add_executable(test_tracker_single_observation ${TEST_DIR}/tracker_single_observation.cpp)
target_link_libraries(test_tracker_single_observation
    rmcs_auto_aim_v2_kernel rmcs_auto_aim_v2_module rmcs_auto_aim_v2_utility)
add_test(NAME test_tracker_single_observation COMMAND test_tracker_single_observation
    ${RMCS_SOURCE_DIR}/config/config.yaml)

# Read model metadata only: no GPU, inference, or model download is needed.
add_executable(test_config_model_shape ${TEST_DIR}/config_model_shape.cpp)
target_link_libraries(test_config_model_shape openvino::runtime yaml-cpp::yaml-cpp)
add_test(NAME test_config_model_shape COMMAND test_config_model_shape
    ${RMCS_SOURCE_DIR}/config/config.yaml ${RMCS_SOURCE_DIR}/models)

# Exposure ordering and completed-frame result semantics with the real fire solver.
add_executable(
    test_observation_event
    ${TEST_DIR}/observation_event_test.cpp
    ${RMCS_SRC_DIR}/kernel/fire_control.cpp
    ${RMCS_SRC_DIR}/module/fire_control/shoot_evaluator.cpp
    ${RMCS_SRC_DIR}/module/fire_control/trajectory_solution.cpp
    ${RMCS_SRC_DIR}/utility/logging/printer.cpp
)
target_link_libraries(test_observation_event rclcpp::rclcpp yaml-cpp::yaml-cpp)
add_test(NAME test_observation_event COMMAND test_observation_event)

# Verify the selected target was actually observed by the real armor/outpost/rune tracker.
file(GLOB_RECURSE OBSERVATION_TEST_MATH ${RMCS_SRC_DIR}/utility/math/*.cpp)
file(GLOB OBSERVATION_TEST_MODELS ${RMCS_SRC_DIR}/module/tracker/model/*.cpp)
add_executable(
    test_tracker_observation
    ${TEST_DIR}/tracker_observation_test.cpp
    ${RMCS_SRC_DIR}/kernel/tracker.cpp
    ${OBSERVATION_TEST_MATH}
    ${OBSERVATION_TEST_MODELS}
    ${RMCS_SRC_DIR}/utility/logging/printer.cpp
    ${RMCS_SRC_DIR}/utility/panic.cpp
)
target_link_libraries(test_tracker_observation rclcpp::rclcpp yaml-cpp::yaml-cpp ${OpenCV_LIBRARIES})
target_link_options(test_tracker_observation PRIVATE -Wl,--wrap=fopen)
file(MAKE_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/observation_event_fixtures)
add_test(NAME test_tracker_observation COMMAND test_tracker_observation
    ${RMCS_SOURCE_DIR}/config/config.yaml ${CMAKE_CURRENT_BINARY_DIR}/observation_event_fixtures)

# Preserve real current-3D fallback after an EKF correction and reinit both fail.
add_executable(
    test_tracker_failed_correction
    ${TEST_DIR}/tracker_failed_correction_test.cpp
    ${RMCS_SRC_DIR}/kernel/tracker.cpp
    ${OBSERVATION_TEST_MATH}
    ${OBSERVATION_TEST_MODELS}
    ${RMCS_SRC_DIR}/kernel/fire_control.cpp
    ${RMCS_SRC_DIR}/module/fire_control/shoot_evaluator.cpp
    ${RMCS_SRC_DIR}/module/fire_control/trajectory_solution.cpp
    ${RMCS_SRC_DIR}/utility/logging/printer.cpp
    ${RMCS_SRC_DIR}/utility/panic.cpp
)
target_link_libraries(test_tracker_failed_correction rclcpp::rclcpp yaml-cpp::yaml-cpp ${OpenCV_LIBRARIES})
target_link_options(test_tracker_failed_correction PRIVATE -Wl,--wrap=fopen)
add_test(NAME test_tracker_failed_correction COMMAND test_tracker_failed_correction
    ${RMCS_SOURCE_DIR}/config/config.yaml ${CMAKE_CURRENT_BINARY_DIR}/observation_event_fixtures)

# Accepted-observation contracts for every persistent tracking model.
foreach(CONTRACT_TEST outpost_correction_contract model_observation_contract)
    add_executable(test_${CONTRACT_TEST}
        ${TEST_DIR}/${CONTRACT_TEST}_test.cpp
        ${RMCS_SRC_DIR}/kernel/tracker.cpp
        ${OBSERVATION_TEST_MATH} ${OBSERVATION_TEST_MODELS}
        ${RMCS_SRC_DIR}/kernel/fire_control.cpp
        ${RMCS_SRC_DIR}/module/fire_control/shoot_evaluator.cpp
        ${RMCS_SRC_DIR}/module/fire_control/trajectory_solution.cpp
        ${RMCS_SRC_DIR}/utility/logging/printer.cpp ${RMCS_SRC_DIR}/utility/panic.cpp)
    target_link_libraries(test_${CONTRACT_TEST} rclcpp::rclcpp yaml-cpp::yaml-cpp ${OpenCV_LIBRARIES})
    target_link_options(test_${CONTRACT_TEST} PRIVATE -Wl,--wrap=fopen)
    add_test(NAME test_${CONTRACT_TEST} COMMAND test_${CONTRACT_TEST}
        ${RMCS_SOURCE_DIR}/config/config.yaml ${CMAKE_CURRENT_BINARY_DIR}/observation_event_fixtures)
endforeach()

# Geometry and measured-ray safety targets; only the obsolete center-height
# planned-front expectation is explicitly replaced by the corrected pitch suite.
# All other registrations above, including continuity/model shape, are retained.
include(${CMAKE_CURRENT_LIST_DIR}/center_intercept.cmake)
