cmake_minimum_required(VERSION 3.8)
project(changle_fsm_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(yasmin REQUIRED)
find_package(yasmin_ros REQUIRED)
find_package(yasmin_viewer REQUIRED)
find_package(changle_fsm_interfaces REQUIRED)

add_library(${PROJECT_NAME}_lib SHARED
  src/states/safety_states.cpp
  src/states/navigation_states.cpp
  src/states/perception_states.cpp
  src/states/manipulation_states.cpp
  src/fsm_builder.cpp
)
target_compile_features(${PROJECT_NAME}_lib PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME}_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}_lib
  rclcpp
  std_msgs
  geometry_msgs
  yasmin
  yasmin_ros
  yasmin_viewer
  changle_fsm_interfaces
)

add_executable(changle_fsm_cpp_node src/fsm_node.cpp)
target_compile_features(changle_fsm_cpp_node PUBLIC cxx_std_17)
target_link_libraries(changle_fsm_cpp_node ${PROJECT_NAME}_lib)
ament_target_dependencies(changle_fsm_cpp_node
  rclcpp
  std_msgs
  geometry_msgs
  yasmin
  yasmin_ros
  yasmin_viewer
  changle_fsm_interfaces
)

install(TARGETS
  ${PROJECT_NAME}_lib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS
  changle_fsm_cpp_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_domain_logic test/test_domain_logic.cpp)
  if(TARGET test_domain_logic)
    target_compile_features(test_domain_logic PRIVATE cxx_std_17)
    target_include_directories(test_domain_logic PRIVATE
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    )
  endif()
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME}_lib)
ament_package()
