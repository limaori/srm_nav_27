cmake_minimum_required(VERSION 3.10)
project(srm27_minco_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/MincoTrajectory.msg"
  "msg/MovingObstacle.msg"
  "msg/VelocityField.msg"
  "msg/PassageHeading.msg"
  "msg/PassageHeadingFeedback.msg"
  "msg/PassageState.msg"
  "msg/PassageCommand.msg"
  "msg/MincoPathRequest.msg"
  DEPENDENCIES std_msgs builtin_interfaces nav_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
