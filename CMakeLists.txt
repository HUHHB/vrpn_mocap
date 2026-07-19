cmake_minimum_required(VERSION 3.5)
project(vrpn_mocap)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
if(NOT WIN32)
  # Re-run Foxy's non-idempotent FindThreads checks inside VRPNConfig.
  unset(THREADS_HAVE_PTHREAD_ARG CACHE)
endif()
find_package(VRPN REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)

add_library(vrpn_mocap
  src/bounded_tracker_remote.cpp
  src/client.cpp
  src/diagnostics.cpp
  src/lifecycle.cpp
  src/tracker.cpp)
target_include_directories(vrpn_mocap PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(vrpn_mocap rclcpp VRPN std_msgs geometry_msgs Eigen3)

install(TARGETS vrpn_mocap
        DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/
        DESTINATION include)

add_executable(client_node src/client_node.cpp)
target_include_directories(client_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(client_node vrpn_mocap)

install(TARGETS client_node
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(rcl_yaml_param_parser REQUIRED)
  # add rclcpp include dir to ament_cppcheck
  get_target_property(ament_cmake_cppcheck_ADDITIONAL_INCLUDE_DIRS
    rclcpp::rclcpp INTERFACE_INCLUDE_DIRECTORIES)
  # Foxy's cppcheck cannot parse gtest's TEST macro; tests are still compiled.
  set(ament_cmake_cppcheck_ADDITIONAL_EXCLUDE test)
  ament_lint_auto_find_test_dependencies()

  ament_add_gtest(test_lifecycle test/test_lifecycle.cpp)
  target_link_libraries(test_lifecycle vrpn_mocap)

  ament_add_gtest(test_diagnostics test/test_diagnostics.cpp)
  target_link_libraries(test_diagnostics vrpn_mocap)

  ament_add_gtest(test_build_smoke test/test_build_smoke.cpp)
  target_link_libraries(test_build_smoke vrpn_mocap)

  ament_add_gtest(test_config_native test/test_config_native.cpp)
  ament_target_dependencies(test_config_native rcl_yaml_param_parser)
  target_compile_definitions(
    test_config_native PRIVATE VRPN_MOCAP_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")

  find_package(PythonInterp REQUIRED)
  add_test(
    NAME test_config_schema
    COMMAND ${PYTHON_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_config_schema.py
            ${CMAKE_CURRENT_SOURCE_DIR})
  add_test(
    NAME test_soak_supervisor_help
    COMMAND ${PYTHON_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/scripts/bounded_soak.py --help)
  add_test(
    NAME test_bounded_soak
    COMMAND ${PYTHON_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_bounded_soak.py
            ${CMAKE_CURRENT_SOURCE_DIR})
endif()

# install launch directory
install(DIRECTORY launch
        DESTINATION share/${PROJECT_NAME})

#install config directory
install(DIRECTORY config
        DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/bounded_soak.py
        DESTINATION lib/${PROJECT_NAME})

ament_package()
