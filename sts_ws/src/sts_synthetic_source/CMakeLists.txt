cmake_minimum_required(VERSION 3.16)
project(sts_synthetic_source)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# The entry point in setup.cfg becomes an installed command that uses this environment's
# Python directly. A generic "env python3" would lose the library path on macOS.
ament_python_install_package(${PROJECT_NAME} SCRIPTS_DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(rclcpp REQUIRED)
  find_package(sts_interfaces REQUIRED)
  add_executable(actor_reader test/actor_reader.cpp)
  target_compile_features(actor_reader PRIVATE cxx_std_17)
  target_compile_options(actor_reader PRIVATE -Wall -Wextra -Wpedantic)
  target_link_libraries(actor_reader
    rclcpp::rclcpp
    sts_interfaces::sts_interfaces__rosidl_typesupport_cpp
  )

  find_package(ament_cmake_pytest REQUIRED)
  set(integration_library_dirs "")
  if(APPLE)
    target_link_options(actor_reader PRIVATE "LINKER:-dead_strip_dylibs")
    get_filename_component(sts_interfaces_library_dir "${sts_interfaces_DIR}/../../../lib" ABSOLUTE)
    set(integration_library_dirs APPEND_LIBRARY_DIRS "${sts_interfaces_library_dir}")
  endif()
  # Reuse the M2 chain harness and its comparison with the pure cores. UDP only, for the
  # reason given in sts_event_detector_cpp. A launch plugin of pytest imports all files of
  # the directory, so the pure test needs the same search path.
  set(window_tests "${CMAKE_CURRENT_SOURCE_DIR}/../sts_window_manager_cpp/test")
  set(tools "${CMAKE_CURRENT_SOURCE_DIR}/../../../tools")
  foreach(name
      test_scene test_receivers test_measure_scenes test_synthetic_source_node
      test_scene_chain test_pause)
    ament_add_pytest_test(${name}
      test/${name}.py
      TIMEOUT 240
      ENV
        "ACTOR_READER=$<TARGET_FILE:actor_reader>"
        "WINDOW_PROBE=${CMAKE_CURRENT_BINARY_DIR}/../sts_window_manager_cpp/window_probe"
        "FASTDDS_BUILTIN_TRANSPORTS=UDPv4"
      APPEND_ENV "PYTHONPATH=${tools}" "PYTHONPATH=${window_tests}"
      ${integration_library_dirs}
    )
  endforeach()

  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
