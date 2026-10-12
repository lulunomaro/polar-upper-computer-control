# center_pitch replaces the legacy center-height planned-front expectation.
# center_intercept_test.cpp stays unchanged as the shared independent oracle and
# remaining contract helpers. See doc/center-waiting-pitch-delivery.md.
add_executable(
    test_center_pitch
    ${CMAKE_CURRENT_LIST_DIR}/center_pitch_test.cpp
    ${RMCS_SRC_DIR}/kernel/fire_control.cpp
    ${RMCS_SRC_DIR}/module/fire_control/shoot_evaluator.cpp
    ${RMCS_SRC_DIR}/module/fire_control/trajectory_solution.cpp
    ${RMCS_SRC_DIR}/utility/logging/printer.cpp
)
target_link_libraries(test_center_pitch rclcpp::rclcpp yaml-cpp::yaml-cpp)
add_test(NAME test_center_pitch COMMAND test_center_pitch)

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

# These targets use the same candidate production source as test_center_pitch.
function(add_pitch_candidate_tool name source_file)
    add_executable(${name}
        ${CMAKE_CURRENT_LIST_DIR}/${source_file}
        ${RMCS_SRC_DIR}/kernel/fire_control.cpp
        ${RMCS_SRC_DIR}/module/fire_control/shoot_evaluator.cpp
        ${RMCS_SRC_DIR}/module/fire_control/trajectory_solution.cpp
        ${RMCS_SRC_DIR}/utility/logging/printer.cpp)
    target_link_libraries(${name} rclcpp::rclcpp yaml-cpp::yaml-cpp)
endfunction()
add_pitch_candidate_tool(test_center_pitch_measured center_pitch_measured_test.cpp)
add_test(NAME test_center_pitch_measured COMMAND test_center_pitch_measured)
add_pitch_candidate_tool(test_center_pitch_regression_candidate center_pitch_regression_test.cpp)
add_test(NAME test_center_pitch_regression_candidate COMMAND test_center_pitch_regression_candidate --fixed)
# Output-only comparison driver. A candidate-only execution is not a before/after
# comparison, so this executable is deliberately not registered as a CTest pass.
add_pitch_candidate_tool(test_center_pitch_unchanged_candidate center_pitch_unchanged_test.cpp)

# Every ordinary/pre-aim branch shares the same optional physical muzzle origin.
foreach(name muzzle_branch_geometry muzzle_nontracking_branches muzzle_solver_convergence)
    add_pitch_candidate_tool(test_${name} ${name}_test.cpp)
    add_test(NAME test_${name} COMMAND test_${name})
endforeach()
