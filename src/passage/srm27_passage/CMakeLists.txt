cmake_minimum_required(VERSION 3.10)
project(srm27_passage)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()
find_package(Eigen3 REQUIRED)

# 核心过洞库（供控制器与规划器链接）
ament_auto_add_library(${PROJECT_NAME} SHARED
  src/passage_executor.cpp
)
target_link_libraries(${PROJECT_NAME} Eigen3::Eigen)

# Nav2 代价图过洞插件
ament_auto_add_library(srm27_passage_costmap_plugin SHARED
  src/plugins/passage_layer.cpp
)
target_link_libraries(srm27_passage_costmap_plugin Eigen3::Eigen)

# Nav2 过洞进度检查插件
ament_auto_add_library(srm27_passage_progress_checker SHARED
  src/plugins/passage_progress_checker.cpp
)

# Nav2 BT v3 过洞锁存条件节点插件
ament_auto_add_library(srm27_passage_bt_nodes SHARED
  src/plugins/passage_committed_bt_node.cpp
)
target_compile_definitions(srm27_passage_bt_nodes PRIVATE BT_PLUGIN_EXPORT)

pluginlib_export_plugin_description_file(nav2_costmap_2d costmap_plugins.xml)
pluginlib_export_plugin_description_file(nav2_core progress_checker_plugins.xml)

install(
  PROGRAMS
    scripts/passage_spin_guard.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  FILES
    scripts/srm_passage.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_passage_rows test/test_passage_rows.cpp)
  target_link_libraries(test_passage_rows ${PROJECT_NAME})

  ament_add_gtest(test_passage_preview test/test_passage_preview.cpp)
  target_link_libraries(test_passage_preview ${PROJECT_NAME})

  ament_add_gtest(test_passage_committed test/test_passage_committed.cpp)
  target_link_libraries(test_passage_committed srm27_passage_bt_nodes)
  set_tests_properties(test_passage_committed PROPERTIES ENVIRONMENT
    "ROS_HOME=${CMAKE_BINARY_DIR}/ros_home;ROS_LOG_DIR=${CMAKE_BINARY_DIR}/ros_home/log")

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_passage_spin_guard test/test_passage_spin_guard.py)
  ament_add_pytest_test(test_semantic_map test/test_semantic_map.py)
endif()

ament_auto_package(USE_SCOPED_HEADER_INSTALL_DIR)
