cmake_minimum_required(VERSION 3.22)
project(delta_description)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(delta_motion REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin REQUIRED COMPONENTS register)

find_package(gz_dartsim_vendor REQUIRED)
find_package(DART REQUIRED CONFIG)

add_library(delta_loop_closure SHARED src/loop_closure_system.cpp)
target_link_libraries(delta_loop_closure PRIVATE
  gz-sim::gz-sim gz-plugin::register dart)
install(TARGETS delta_loop_closure LIBRARY DESTINATION lib)
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/${PROJECT_NAME}.dsv.in")

add_executable(delta_tf src/delta_tf_node.cpp)
target_link_libraries(delta_tf
  delta_motion::delta_kinematics rclcpp::rclcpp tf2_ros::tf2_ros
  ${geometry_msgs_TARGETS} ${sensor_msgs_TARGETS} ${visualization_msgs_TARGETS})
install(TARGETS delta_tf DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config meshes sdf urdf DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_add_pytest_test(test_geometry test/test_geometry.py)
  ament_add_pytest_test(test_models_match test/test_models_match.py)
  add_launch_test(test/test_delta_tf.py)
  ament_add_gtest(closed_chain_test test/closed_chain_test.cpp TIMEOUT 120
    ENV GZ_SIM_SYSTEM_PLUGIN_PATH=${CMAKE_CURRENT_BINARY_DIR})
  add_dependencies(closed_chain_test delta_loop_closure)
  target_link_libraries(closed_chain_test
    delta_motion::delta_kinematics gz-sim::gz-sim)
  target_compile_definitions(closed_chain_test PRIVATE
    SDF_FILE="${CMAKE_CURRENT_SOURCE_DIR}/sdf/delta.sdf"
    GEOMETRY_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/delta_geometry.yaml")
endif()

ament_package()
