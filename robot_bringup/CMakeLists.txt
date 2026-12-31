cmake_minimum_required(VERSION 3.22)
project(robot_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/plot_workspace.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_motion.py TIMEOUT 90)
  add_launch_test(test/test_sim.py TIMEOUT 150)
  add_launch_test(test/test_cell.py TARGET test_cell_sort TIMEOUT 150)
  add_launch_test(test/test_cell.py TARGET test_cell_pack TIMEOUT 150 ENV DELTA_TEST=pack)
endif()

ament_package()
