cmake_minimum_required(VERSION 3.16)
project(sts_event_detector_cpp)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(sts_interfaces REQUIRED)

add_library(braking_detector STATIC src/braking_detector.cpp)
target_compile_features(braking_detector PUBLIC cxx_std_17)
set_target_properties(braking_detector PROPERTIES CXX_EXTENSIONS OFF)
target_include_directories(braking_detector PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
add_executable(event_detector_node src/event_detector_node.cpp)
target_link_libraries(event_detector_node
  braking_detector
  rclcpp::rclcpp
  rcl_interfaces::rcl_interfaces__rosidl_typesupport_cpp
  builtin_interfaces::builtin_interfaces__rosidl_typesupport_cpp
  sts_interfaces::sts_interfaces__rosidl_typesupport_cpp
)
if(APPLE)
  target_link_options(event_detector_node PRIVATE "LINKER:-dead_strip_dylibs")
endif()
install(TARGETS event_detector_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(TARGETS braking_detector EXPORT export_braking_detector ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_braking_detector HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_braking_detector test/test_braking_detector.cpp)
  if(APPLE AND GTEST_FROM_SOURCE_FOUND)
    # Match the vendor GoogleTest headers and sources on RoboStack macOS.
    target_compile_options(gtest PUBLIC "-iquote${GTEST_FROM_SOURCE_INCLUDE_DIRS}")
  endif()
  target_link_libraries(test_braking_detector braking_detector)

  add_executable(braking_probe test/braking_probe.cpp)
  target_link_libraries(braking_probe braking_detector)
  find_package(ament_cmake_pytest REQUIRED)
  set(integration_library_dirs "")
  if(APPLE)
    get_filename_component(sts_interfaces_library_dir "${sts_interfaces_DIR}/../../../lib" ABSOLUTE)
    set(integration_library_dirs APPEND_LIBRARY_DIRS "${sts_interfaces_library_dir}")
  endif()
  # Use UDP only. When nodes stall or start together, Fast DDS 2.14.6 can remove a
  # shared-memory port that is still in use, and one node then never hears the other.
  ament_add_pytest_test(test_event_detector_node_integration
    test/test_event_detector_node_integration.py
    TIMEOUT 180
    ENV "BRAKING_PROBE=$<TARGET_FILE:braking_probe>" "FASTDDS_BUILTIN_TRANSPORTS=UDPv4"
    ${integration_library_dirs}
  )
  ament_add_pytest_test(test_braking_acceptance
    test/test_braking_acceptance.py
    TIMEOUT 180
    ENV "BRAKING_PROBE=$<TARGET_FILE:braking_probe>" "FASTDDS_BUILTIN_TRANSPORTS=UDPv4"
    ${integration_library_dirs}
  )
  set(regression "${CMAKE_CURRENT_SOURCE_DIR}/../../../tools/m2_3b_verify.py")
  if(EXISTS "${regression}")
    ament_add_test(braking_regression
      COMMAND "${Python3_EXECUTABLE}" -B "${regression}" --probe "$<TARGET_FILE:braking_probe>"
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
