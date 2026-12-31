cmake_minimum_required(VERSION 3.22)
project(delta_motion)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)  # planning time matters
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(ruckig REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(robot_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(trajectory_msgs REQUIRED)

add_library(delta_kinematics SHARED src/kinematics.cpp)
target_include_directories(delta_kinematics PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(delta_kinematics PUBLIC Eigen3::Eigen PRIVATE yaml-cpp::yaml-cpp)

add_library(delta_planner SHARED src/planner.cpp)
target_link_libraries(delta_planner PUBLIC delta_kinematics ruckig::ruckig)

add_executable(motion_node src/motion_node.cpp)
target_link_libraries(motion_node
  delta_planner rclcpp::rclcpp rclcpp_action::rclcpp_action tf2::tf2
  ${geometry_msgs_TARGETS} ${robot_interfaces_TARGETS} ${sensor_msgs_TARGETS} ${std_msgs_TARGETS}
  ${trajectory_msgs_TARGETS})
add_executable(workspace_map src/workspace_map.cpp)
target_link_libraries(workspace_map delta_kinematics)

install(TARGETS motion_node workspace_map DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS delta_kinematics delta_planner EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 ruckig)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_kinematics test/test_kinematics.cpp)
  target_link_libraries(test_kinematics delta_kinematics)
  ament_add_gtest(test_planner test/test_planner.cpp)
  target_link_libraries(test_planner delta_planner)
  foreach(name test_kinematics test_planner)
    target_compile_definitions(${name} PRIVATE
      GEOMETRY_FILE="${CMAKE_CURRENT_SOURCE_DIR}/../delta_description/config/delta_geometry.yaml")
  endforeach()
endif()

ament_package()
