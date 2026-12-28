cmake_minimum_required(VERSION 3.16)
project(sts_window_manager_cpp)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(sts_interfaces REQUIRED)

add_library(window_manager STATIC src/window_manager.cpp)
target_compile_features(window_manager PUBLIC cxx_std_17)
set_target_properties(window_manager PROPERTIES CXX_EXTENSIONS OFF)
target_compile_options(window_manager PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(window_manager PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
add_executable(window_manager_node src/window_manager_node.cpp)
target_compile_options(window_manager_node PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(window_manager_node
  window_manager
  rclcpp::rclcpp
  rcl_interfaces::rcl_interfaces__rosidl_typesupport_cpp
  builtin_interfaces::builtin_interfaces__rosidl_typesupport_cpp
  sts_interfaces::sts_interfaces__rosidl_typesupport_cpp
)
if(APPLE)
  target_link_options(window_manager_node PRIVATE "LINKER:-dead_strip_dylibs")
endif()
install(TARGETS window_manager_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(TARGETS window_manager EXPORT export_window_manager ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_window_manager HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  # The braking detector supplies real triggers to the tests only.
  find_package(sts_event_detector_cpp REQUIRED)
  ament_add_gtest(test_window_manager test/test_window_manager.cpp)
  if(APPLE AND GTEST_FROM_SOURCE_FOUND)
    # Match the vendor GoogleTest headers and sources on RoboStack macOS.
    target_compile_options(gtest PUBLIC "-iquote${GTEST_FROM_SOURCE_INCLUDE_DIRS}")
  endif()
  target_link_libraries(test_window_manager
    window_manager sts_event_detector_cpp::braking_detector)

  find_package(sts_ego_state_cpp REQUIRED)
  add_executable(window_probe test/window_probe.cpp)
  target_link_libraries(window_probe
    window_manager sts_event_detector_cpp::braking_detector
    sts_ego_state_cpp::ego_kinematics_estimator)
  find_package(ament_cmake_pytest REQUIRED)
  set(integration_library_dirs "")
  if(APPLE)
    get_filename_component(sts_interfaces_library_dir "${sts_interfaces_DIR}/../../../lib" ABSOLUTE)
    set(integration_library_dirs APPEND_LIBRARY_DIRS "${sts_interfaces_library_dir}")
  endif()
  # UDP only, for the reason given in sts_event_detector_cpp. The tools directory holds
  # the Python definition that supplies random input and parses the pure core's output.
  ament_add_pytest_test(test_window_manager_node_integration
    test/test_window_manager_node_integration.py
    TIMEOUT 240
    ENV "WINDOW_PROBE=$<TARGET_FILE:window_probe>" "FASTDDS_BUILTIN_TRANSPORTS=UDPv4"
    APPEND_ENV "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/../../../tools"
    ${integration_library_dirs}
  )
  ament_add_pytest_test(test_vehicle_chain
    test/test_vehicle_chain.py
    TIMEOUT 240
    ENV "WINDOW_PROBE=$<TARGET_FILE:window_probe>" "FASTDDS_BUILTIN_TRANSPORTS=UDPv4"
    APPEND_ENV "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/../../../tools"
    ${integration_library_dirs}
  )
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  set(regression "${CMAKE_CURRENT_SOURCE_DIR}/../../../tools/m2_4a_verify.py")
  if(EXISTS "${regression}")
    find_package(ament_cmake_test REQUIRED)
    ament_add_test(window_regression
      COMMAND "${Python3_EXECUTABLE}" -B "${regression}" --probe "$<TARGET_FILE:window_probe>"
      GENERATE_RESULT_FOR_RETURN_CODE_ZERO
      TIMEOUT 60
    )
  endif()

  # Register cppcheck once with its GoogleTest macro model.
  find_package(ament_lint_auto REQUIRED)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_cppcheck)
  ament_lint_auto_find_test_dependencies()
  ament_cppcheck(LIBRARIES googletest INCLUDE_DIRS "${CMAKE_CURRENT_SOURCE_DIR}/include")
endif()

ament_package()
