cmake_minimum_required(VERSION 3.16)
project(sts_visualization_cpp)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sts_interfaces REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

add_library(scene_painter STATIC src/scene_painter.cpp)
target_compile_features(scene_painter PUBLIC cxx_std_17)
set_target_properties(scene_painter PROPERTIES CXX_EXTENSIONS OFF)
target_compile_options(scene_painter PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(scene_painter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(scene_painter PUBLIC
  builtin_interfaces::builtin_interfaces__rosidl_typesupport_cpp
  geometry_msgs::geometry_msgs__rosidl_typesupport_cpp
  nav_msgs::nav_msgs__rosidl_typesupport_cpp
  sts_interfaces::sts_interfaces__rosidl_typesupport_cpp
  visualization_msgs::visualization_msgs__rosidl_typesupport_cpp
  tf2::tf2
  tf2_geometry_msgs::tf2_geometry_msgs
)
foreach(name odometry_tf_node scene_markers_node)
  add_executable(${name} src/${name}.cpp)
  target_compile_options(${name} PRIVATE -Wall -Wextra -Wpedantic)
  target_link_libraries(${name}
    scene_painter
    rclcpp::rclcpp
    rcl_interfaces::rcl_interfaces__rosidl_typesupport_cpp
    tf2_ros::tf2_ros
  )
  if(APPLE)
    target_link_options(${name} PRIVATE "LINKER:-dead_strip_dylibs")
  endif()
  install(TARGETS ${name} DESTINATION lib/${PROJECT_NAME})
endforeach()
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_scene_painter test/test_scene_painter.cpp)
  if(APPLE AND GTEST_FROM_SOURCE_FOUND)
    # Match the vendor GoogleTest headers and sources on RoboStack macOS.
    target_compile_options(gtest PUBLIC "-iquote${GTEST_FROM_SOURCE_INCLUDE_DIRS}")
  endif()
  target_link_libraries(test_scene_painter scene_painter)
  if(APPLE)
    # As in the nodes, omit unused RoboStack Python generator dylibs.
    target_link_options(test_scene_painter PRIVATE "LINKER:-dead_strip_dylibs")
  endif()

  find_package(ament_cmake_pytest REQUIRED)
  set(integration_library_dirs "")
  if(APPLE)
    get_filename_component(sts_interfaces_library_dir "${sts_interfaces_DIR}/../../../lib" ABSOLUTE)
    set(integration_library_dirs APPEND_LIBRARY_DIRS "${sts_interfaces_library_dir}")
  endif()
  # The expected motion and the small ROS helpers come from the earlier test directories.
  ament_add_pytest_test(test_visualization_nodes
    test/test_visualization_nodes.py
    TIMEOUT 120
    ENV "FASTDDS_BUILTIN_TRANSPORTS=UDPv4"
    APPEND_ENV
      "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/../../../tools"
      "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/../sts_window_manager_cpp/test"
      "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/../sts_synthetic_source/test"
    ${integration_library_dirs}
  )

  find_package(ament_lint_auto REQUIRED)
  # Register cppcheck once with its GoogleTest macro model.
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_cppcheck)
  ament_lint_auto_find_test_dependencies()
  ament_cppcheck(LIBRARIES googletest INCLUDE_DIRS "${CMAKE_CURRENT_SOURCE_DIR}/include")
endif()

ament_package()
