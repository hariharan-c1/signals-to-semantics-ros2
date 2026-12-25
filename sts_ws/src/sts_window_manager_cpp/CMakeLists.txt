cmake_minimum_required(VERSION 3.16)
project(sts_window_manager_cpp)

find_package(ament_cmake REQUIRED)

add_library(window_manager STATIC src/window_manager.cpp)
target_compile_features(window_manager PUBLIC cxx_std_17)
set_target_properties(window_manager PROPERTIES CXX_EXTENSIONS OFF)
target_compile_options(window_manager PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(window_manager PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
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

  add_executable(window_probe test/window_probe.cpp)
  target_link_libraries(window_probe
    window_manager sts_event_detector_cpp::braking_detector)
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
