cmake_minimum_required(VERSION 3.8)
project(srm27_gazebo_simulator)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})
find_package(rclcpp REQUIRED)
find_package(srm27_minco_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)

# Gazebo Fortress 对应的版本：ignition-gazebo6 / ignition-transport11 / ignition-msgs8
find_package(ignition-cmake2 REQUIRED)
find_package(ignition-gazebo6 REQUIRED)
find_package(ignition-math6 REQUIRED)
set(IGN_GAZEBO_VER 6)
find_package(ignition-transport11 REQUIRED)
set(IGN_TRANSPORT_VER 11)
find_package(ignition-msgs8 REQUIRED)
set(IGN_MSGS_VER 8)

# ---------------------------------------------------------------- 底盘速度插件
# SRM 自有的速度执行插件，替换旧步兵的 MecanumDrive2 与 rmoss_gz_base 底盘控制器。
add_library(srm_velocity_system SHARED
  plugins/srm_velocity_system/SrmVelocitySystem.cc
)
target_include_directories(srm_velocity_system PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/plugins/srm_velocity_system
)
target_link_libraries(srm_velocity_system
  rclcpp::rclcpp
  ${srm27_minco_interfaces_TARGETS}
  ignition-gazebo${IGN_GAZEBO_VER}::ignition-gazebo${IGN_GAZEBO_VER}
)

add_library(srm_random_obstacle_system SHARED plugins/RandomObstacleSystem.cc)
target_link_libraries(srm_random_obstacle_system
  ignition-gazebo${IGN_GAZEBO_VER}::ignition-gazebo${IGN_GAZEBO_VER})

# ---------------------------------------------------------------- 速度适配器
# 订阅 ROS 侧 cmd_vel_sim，校验后转发到 Gazebo Transport，并做单调时钟超时清零。
add_executable(srm_velocity_adapter src/srm_velocity_adapter_node.cpp)
target_link_libraries(srm_velocity_adapter
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${diagnostic_msgs_TARGETS}
  ignition-transport${IGN_TRANSPORT_VER}::core
  ignition-msgs${IGN_MSGS_VER}::ignition-msgs${IGN_MSGS_VER}
)

install(TARGETS srm_velocity_system srm_velocity_adapter srm_random_obstacle_system
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/srm_velocity_system.dsv.in")
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/gazebo.dsv.in")

install(DIRECTORY
  config
  launch
  worlds
  resource
  DESTINATION share/${PROJECT_NAME}
)

# 直接 ros2 launch 也使用工作区按目录标定的地图和场景。
set(maps_dir "${CMAKE_CURRENT_SOURCE_DIR}/../../../maps")
set(installed_maps "share/${PROJECT_NAME}/maps")
file(GLOB map_files CONFIGURE_DEPENDS "${maps_dir}/*/*.yaml")
foreach(map_file IN LISTS map_files)
  get_filename_component(map_dir "${map_file}" DIRECTORY)
  get_filename_component(map_name "${map_dir}" NAME)
  if(map_file STREQUAL "${map_dir}/${map_name}.yaml")
    install(FILES "${map_file}" "${map_dir}/${map_name}.pgm"
      DESTINATION "${installed_maps}/${map_name}")
    if(IS_DIRECTORY "${map_dir}/simulation")
      install(DIRECTORY "${map_dir}/simulation" DESTINATION "${installed_maps}/${map_name}")
    endif()
  endif()
endforeach()
if(IS_DIRECTORY "${maps_dir}/pcd")
  install(DIRECTORY "${maps_dir}/pcd" DESTINATION "${installed_maps}"
    FILES_MATCHING PATTERN "*.pcd" PATTERN "map_bundles" EXCLUDE)
  # 只安装随官方仿真场地版本化的完整地图包。
  foreach(field IN ITEMS rmuc_2027 rmul_2027)
    install(DIRECTORY "${maps_dir}/pcd/map_bundles/${field}"
      DESTINATION "${installed_maps}/pcd/map_bundles")
  endforeach()
endif()

install(FILES LICENSE RESOURCE_SOURCES.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_obstacle_motion test/test_obstacle_motion.cpp)
  target_include_directories(test_obstacle_motion PRIVATE plugins)
  target_link_libraries(test_obstacle_motion ignition-math6::ignition-math6)
  ament_add_gtest(test_gimbal_world_rate test/test_gimbal_world_rate.cpp)
  target_include_directories(test_gimbal_world_rate PRIVATE plugins/srm_velocity_system)
  target_link_libraries(test_gimbal_world_rate ${srm27_minco_interfaces_TARGETS})
  find_package(ament_lint_auto REQUIRED)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE
    ament_cmake_copyright
    ament_cmake_cpplint
    ament_cmake_uncrustify
    ament_cmake_flake8
    ament_cmake_pep257
  )
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
