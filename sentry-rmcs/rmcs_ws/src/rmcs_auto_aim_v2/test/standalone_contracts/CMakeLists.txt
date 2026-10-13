cmake_minimum_required(VERSION 3.22)
project(center_pitch_aim_contracts LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
# No dependency downloads or ROS executor transport. Only logging adapters below
# are stubbed; Tracker/Fire/models and utility/clock.hpp remain production code.
get_filename_component(PACKAGE "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
set(SRC ${PACKAGE}/src)
set(TEST ${PACKAGE}/test)
option(ENABLE_SANITIZERS "Build with AddressSanitizer and UndefinedBehaviorSanitizer" ON)
find_package(Threads REQUIRED)
find_path(EIGEN3_INCLUDE_DIR Eigen/Core PATH_SUFFIXES eigen3 REQUIRED)
find_path(OPENCV_INCLUDE_DIR opencv2/core.hpp PATH_SUFFIXES opencv4 REQUIRED)
find_path(YAMLCPP_INCLUDE_DIR yaml-cpp/yaml.h REQUIRED)
find_library(YAMLCPP_LIBRARY NAMES yaml-cpp REQUIRED)
set(CONTRACT_LIBRARIES ${YAMLCPP_LIBRARY} Threads::Threads)
foreach(MODULE core imgproc calib3d features2d flann)
 find_library(OPENCV_${MODULE}_LIBRARY NAMES opencv_${MODULE} REQUIRED)
 list(APPEND CONTRACT_LIBRARIES ${OPENCV_${MODULE}_LIBRARY})
endforeach()
add_compile_options(-O1 -Wall -Wextra -Wpedantic -Werror)
if(ENABLE_SANITIZERS)
 add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
 add_link_options(-fsanitize=address,undefined)
endif()
# Production SRC comes before the logging-only test shims. No clock shim exists.
include_directories(${SRC} ${SRC}/kernel ${CMAKE_CURRENT_SOURCE_DIR}/shims)
include_directories(SYSTEM ${EIGEN3_INCLUDE_DIR} ${OPENCV_INCLUDE_DIR} ${YAMLCPP_INCLUDE_DIR})
file(GLOB_RECURSE MATH ${SRC}/utility/math/*.cpp)
file(GLOB MODELS ${SRC}/module/tracker/model/*.cpp)
add_library(production OBJECT ${SRC}/kernel/tracker.cpp ${MATH} ${MODELS}
 ${SRC}/kernel/fire_control.cpp ${SRC}/module/fire_control/shoot_evaluator.cpp
 ${SRC}/module/fire_control/trajectory_solution.cpp ${SRC}/utility/logging/printer.cpp ${SRC}/utility/panic.cpp)
enable_testing()
file(MAKE_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/fixtures)
# Replaces only the obsolete center-height planned-front execution; the original
# helper/oracle source stays unchanged. All nine other old contracts remain.
foreach(NAME observation_event tracker_observation tracker_failed_correction outpost_correction_contract model_observation_contract control_safety degraded_alignment center_pitch center_pitch_measured center_pitch_regression_candidate measured_ray_gate tracker_single_observation muzzle_branch_geometry muzzle_nontracking_branches muzzle_solver_convergence)
 if(NAME STREQUAL "tracker_single_observation")
  set(FILE ${TEST}/${NAME}.cpp)
 elseif(NAME STREQUAL "center_pitch_regression_candidate")
  set(FILE ${TEST}/center_pitch_regression_test.cpp)
 else()
  set(FILE ${TEST}/${NAME}_test.cpp)
 endif()
 add_executable(${NAME} ${FILE} $<TARGET_OBJECTS:production>)
 target_link_libraries(${NAME} PRIVATE ${CONTRACT_LIBRARIES})
 if(NAME MATCHES "^(tracker_observation|tracker_failed_correction|outpost_correction_contract|model_observation_contract)$")
  target_link_options(${NAME} PRIVATE -Wl,--wrap=fopen)
  add_test(NAME ${NAME} COMMAND ${NAME} ${PACKAGE}/config/config.yaml ${CMAKE_CURRENT_BINARY_DIR}/fixtures)
 elseif(NAME STREQUAL "tracker_single_observation")
  add_test(NAME ${NAME} COMMAND ${NAME} ${PACKAGE}/config/config.yaml)
 elseif(NAME STREQUAL "center_pitch_regression_candidate")
  add_test(NAME ${NAME} COMMAND ${NAME} --fixed)
 elseif(NAME STREQUAL "degraded_alignment")
  add_test(NAME ${NAME} COMMAND ${NAME} --expect-safe)
 elseif(NAME STREQUAL "measured_ray_gate")
  target_compile_definitions(${NAME} PRIVATE MEASURED_GATE_FIXED)
  add_test(NAME ${NAME} COMMAND ${NAME} --expect-fixed)
 else()
  add_test(NAME ${NAME} COMMAND ${NAME})
 endif()
 set_tests_properties(${NAME} PROPERTIES ENVIRONMENT "ASAN_OPTIONS=detect_leaks=0;UBSAN_OPTIONS=halt_on_error=1")
endforeach()

# Build the non-target-branch candidate output driver, but do not count it as a
# baseline comparison or CTest. No external baseline objects/sources are used.
add_executable(center_pitch_unchanged_candidate ${TEST}/center_pitch_unchanged_test.cpp
 $<TARGET_OBJECTS:production>)
target_link_libraries(center_pitch_unchanged_candidate PRIVATE ${CONTRACT_LIBRARIES})

# Output-only zero-extrinsic comparison driver. Compare against a separately
# frozen baseline; a candidate-only run is not an equivalence test.
add_executable(zero_muzzle_branch_equivalence
 ${TEST}/zero_muzzle_branch_equivalence_test.cpp $<TARGET_OBJECTS:production>)
target_link_libraries(zero_muzzle_branch_equivalence PRIVATE ${CONTRACT_LIBRARIES})
