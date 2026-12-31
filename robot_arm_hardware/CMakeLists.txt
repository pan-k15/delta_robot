cmake_minimum_required(VERSION 3.22)
project(robot_arm_hardware)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(delta_motion REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(std_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(delta_drive SHARED src/drive_bus.cpp src/delta_drive.cpp src/mock_bus.cpp)
target_include_directories(delta_drive PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(delta_drive PUBLIC delta_motion::delta_kinematics PRIVATE yaml-cpp::yaml-cpp)

add_library(delta_system SHARED src/delta_system.cpp)
target_link_libraries(delta_system PRIVATE
  delta_drive hardware_interface::hardware_interface pluginlib::pluginlib rclcpp::rclcpp
  realtime_tools::realtime_tools ${diagnostic_msgs_TARGETS} ${std_msgs_TARGETS})
pluginlib_export_plugin_description_file(hardware_interface robot_arm_hardware.xml)

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS delta_drive delta_system
  LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_delta_drive test/test_delta_drive.cpp)
  target_link_libraries(test_delta_drive delta_drive)
  target_compile_definitions(test_delta_drive PRIVATE
    DRIVE_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/delta.yaml"
    GEOMETRY_FILE="${CMAKE_CURRENT_SOURCE_DIR}/../delta_description/config/delta_geometry.yaml")
endif()

ament_package()
