cmake_minimum_required(VERSION 3.22)
project(robot_interfaces)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ClassBin.msg"
  "msg/ConveyorState.msg"
  "msg/DetectedItem.msg"
  "msg/DetectedItemArray.msg"
  "msg/FailureReason.msg"
  "msg/PlacementResult.msg"
  "msg/ReasonCount.msg"
  "srv/SetConveyorSpeed.srv"
  "action/PackTrays.action"
  "action/PickPlace.action"
  "action/SortItems.action"
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs
)
ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_interfaces test/test_interfaces.py)
endif()

ament_package()
