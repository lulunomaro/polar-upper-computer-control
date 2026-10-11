add_executable(
    test_center_intercept
    ${CMAKE_CURRENT_LIST_DIR}/center_intercept_test.cpp
    ${RMCS_SRC_DIR}/kernel/fire_control.cpp
    ${RMCS_SRC_DIR}/module/fire_control/shoot_evaluator.cpp
    ${RMCS_SRC_DIR}/module/fire_control/trajectory_solution.cpp
    ${RMCS_SRC_DIR}/utility/logging/printer.cpp
)
target_link_libraries(test_center_intercept rclcpp::rclcpp yaml-cpp::yaml-cpp)
add_test(NAME test_center_intercept COMMAND test_center_intercept)

# The original center suite is included as test helpers by this separate test.
add_executable(
    test_measured_ray_gate
    ${CMAKE_CURRENT_LIST_DIR}/measured_ray_gate_test.cpp
    ${RMCS_SRC_DIR}/kernel/fire_control.cpp
    ${RMCS_SRC_DIR}/module/fire_control/shoot_evaluator.cpp
    ${RMCS_SRC_DIR}/module/fire_control/trajectory_solution.cpp
    ${RMCS_SRC_DIR}/utility/logging/printer.cpp
)
target_compile_definitions(test_measured_ray_gate PRIVATE MEASURED_GATE_FIXED)
target_link_libraries(test_measured_ray_gate rclcpp::rclcpp yaml-cpp::yaml-cpp)
add_test(NAME test_measured_ray_gate COMMAND test_measured_ray_gate --expect-fixed)
