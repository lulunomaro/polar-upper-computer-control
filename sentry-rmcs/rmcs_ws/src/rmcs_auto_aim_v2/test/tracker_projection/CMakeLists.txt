cmake_minimum_required(VERSION 3.22)
project(tracker_projection_regression LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
find_package(OpenCV REQUIRED COMPONENTS core calib3d)
find_package(Eigen3 REQUIRED)
add_executable(tracker_projection_jacobian_test ../tracker_projection_jacobian_test.cpp)
target_include_directories(tracker_projection_jacobian_test PRIVATE ../../src ${OpenCV_INCLUDE_DIRS})
target_link_libraries(tracker_projection_jacobian_test PRIVATE Eigen3::Eigen ${OpenCV_LIBS})
target_compile_options(tracker_projection_jacobian_test PRIVATE -Wall -Wextra -Wpedantic -Werror)
enable_testing()
add_test(NAME tracker_projection_jacobian COMMAND tracker_projection_jacobian_test)
set(SRC ${CMAKE_CURRENT_SOURCE_DIR}/../../src)
add_executable(tracker_model_rotation_test ../tracker_model_rotation_test.cpp
 ${SRC}/module/tracker/model/robot.cpp ${SRC}/utility/math/robot.cpp
 ${SRC}/utility/math/camera.cpp ${SRC}/utility/math/reprojection.cpp
 ${SRC}/utility/math/solve_pnp/pnp_solution.cpp)
target_include_directories(tracker_model_rotation_test BEFORE PRIVATE shims)
target_include_directories(tracker_model_rotation_test PRIVATE ${SRC} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(tracker_model_rotation_test PRIVATE Eigen3::Eigen ${OpenCV_LIBS})
target_compile_options(tracker_model_rotation_test PRIVATE -Wall -Wextra -Wpedantic -Werror)
add_test(NAME tracker_model_rotation COMMAND tracker_model_rotation_test)
add_executable(tracker_observation_consistency_test ../tracker_observation_consistency_test.cpp)
target_include_directories(tracker_observation_consistency_test PRIVATE ${SRC})
target_compile_options(tracker_observation_consistency_test PRIVATE -Wall -Wextra -Wpedantic -Werror)
add_test(NAME tracker_observation_consistency COMMAND tracker_observation_consistency_test)
find_package(yaml-cpp REQUIRED)
add_executable(tracker_posterior_readiness_test ../tracker_posterior_readiness_test.cpp
 ${SRC}/module/tracker/model/robot.cpp ${SRC}/utility/math/robot.cpp
 ${SRC}/utility/math/camera.cpp ${SRC}/utility/math/reprojection.cpp
 ${SRC}/utility/math/solve_pnp/pnp_solution.cpp)
target_include_directories(tracker_posterior_readiness_test BEFORE PRIVATE shims)
target_include_directories(tracker_posterior_readiness_test PRIVATE ${SRC} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(tracker_posterior_readiness_test PRIVATE Eigen3::Eigen ${OpenCV_LIBS} yaml-cpp)
target_compile_options(tracker_posterior_readiness_test PRIVATE -Wall -Wextra -Wpedantic -Werror)
add_test(NAME tracker_posterior_readiness COMMAND tracker_posterior_readiness_test
 ${CMAKE_CURRENT_SOURCE_DIR}/fixtures/initial_association.json)
