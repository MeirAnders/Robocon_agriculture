cmake_minimum_required(VERSION 3.8)
project(changle_fsm_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/VineInfo.msg"
  "msg/MatchState.msg"
  "msg/SafetyStatus.msg"
  "srv/DetectVine.srv"
  "srv/SetMechanismMode.srv"
  "action/NavigateZone.action"
  "action/ClampAndDetachVine.action"
  "action/WindVine.action"
  "action/PlaceVine.action"
  DEPENDENCIES std_msgs geometry_msgs builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
