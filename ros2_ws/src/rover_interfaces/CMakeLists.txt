cmake_minimum_required(VERSION 3.14)
project(rover_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(action_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Observation.msg"
  "msg/Intent.msg"
  "msg/Decision.msg"
  "msg/Feedback.msg"
  "msg/TaskEvidence.msg"
  "msg/MissionState.msg"
  "action/ExecuteTask.action"
  "action/Manipulate.action"
  DEPENDENCIES action_msgs builtin_interfaces std_msgs geometry_msgs
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_gtest(test_generated_types test/test_generated_types.cpp)
  rosidl_get_typesupport_target(cpp_support ${PROJECT_NAME} rosidl_typesupport_cpp)
  target_link_libraries(test_generated_types "${cpp_support}")
  ament_add_pytest_test(test_cdr test/test_cdr.py)
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
