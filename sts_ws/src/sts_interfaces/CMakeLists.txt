cmake_minimum_required(VERSION 3.10)
project(sts_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ActorState.msg"
  "msg/ActorStateArray.msg"
  "msg/EgoState.msg"
  "msg/BrakeEvent.msg"
  "msg/ScenarioWindow.msg"
  "srv/FinishInput.srv"
  DEPENDENCIES std_msgs builtin_interfaces geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
