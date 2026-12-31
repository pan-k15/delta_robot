cmake_minimum_required(VERSION 3.22)
project(robot_simulation)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(controller_interface REQUIRED)
find_package(gz_math_vendor REQUIRED)
find_package(gz-math REQUIRED)
find_package(gz_msgs_vendor REQUIRED)
find_package(gz-msgs REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin REQUIRED COMPONENTS register)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)
find_package(gz_transport_vendor REQUIRED)
find_package(gz-transport REQUIRED)
find_package(joint_state_broadcaster REQUIRED)
find_package(joint_trajectory_controller REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_interfaces REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(vacuum_cup SHARED src/vacuum_cup_system.cpp)
target_link_libraries(vacuum_cup PRIVATE
  gz-sim::gz-sim gz-plugin::register gz-transport::gz-transport gz-msgs::gz-msgs)

add_library(start_moving SHARED src/start_moving_system.cpp)
target_link_libraries(start_moving PRIVATE gz-sim::gz-sim gz-plugin::register)

add_library(exact_time SHARED src/exact_time.cpp)
ament_target_dependencies(exact_time
  controller_interface joint_state_broadcaster joint_trajectory_controller pluginlib)
target_link_libraries(exact_time gz-sim::gz-sim gz-plugin::register)
pluginlib_export_plugin_description_file(controller_interface controller_plugins.xml)

add_executable(cell_io src/cell_io_node.cpp)
target_link_libraries(cell_io rclcpp::rclcpp gz-transport::gz-transport gz-msgs::gz-msgs
  ${rosgraph_msgs_TARGETS} ${robot_interfaces_TARGETS} ${std_msgs_TARGETS} ${std_srvs_TARGETS})

add_executable(item_spawner src/item_spawner_node.cpp)
target_link_libraries(item_spawner rclcpp::rclcpp yaml-cpp::yaml-cpp gz-math::gz-math
  gz-transport::gz-transport gz-msgs::gz-msgs ${robot_interfaces_TARGETS} ${std_srvs_TARGETS})

install(TARGETS vacuum_cup start_moving exact_time LIBRARY DESTINATION lib)
install(TARGETS cell_io item_spawner DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config worlds DESTINATION share/${PROJECT_NAME})
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/${PROJECT_NAME}.dsv.in")

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_gtest(test_item_stream test/test_item_stream.cpp)
  target_include_directories(test_item_stream PRIVATE src)
  ament_add_pytest_test(test_world test/test_world.py)
endif()

ament_package()
