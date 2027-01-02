cmake_minimum_required(VERSION 3.16)
project(sts_bringup)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME} SCRIPTS_DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch rviz DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  set(integration_library_dirs "")
  if(APPLE)
    find_package(sts_interfaces REQUIRED)
    get_filename_component(sts_interfaces_library_dir "${sts_interfaces_DIR}/../../../lib" ABSOLUTE)
    set(integration_library_dirs APPEND_LIBRARY_DIRS "${sts_interfaces_library_dir}")
  endif()
  # The expected motion and the small ROS helpers come from the earlier test directories.
  set(source_tests "${CMAKE_CURRENT_SOURCE_DIR}/../sts_synthetic_source/test")
  set(window_tests "${CMAKE_CURRENT_SOURCE_DIR}/../sts_window_manager_cpp/test")
  set(tools "${CMAKE_CURRENT_SOURCE_DIR}/../../../tools")
  foreach(name test_comparison test_replay_gate test_failures test_runs test_view)
    ament_add_pytest_test(${name}
      test/${name}.py
      TIMEOUT 240
      ENV "FASTDDS_BUILTIN_TRANSPORTS=UDPv4"
      APPEND_ENV
        "PYTHONPATH=${tools}" "PYTHONPATH=${window_tests}" "PYTHONPATH=${source_tests}"
      ${integration_library_dirs}
    )
  endforeach()

  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
