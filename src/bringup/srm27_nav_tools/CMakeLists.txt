cmake_minimum_required(VERSION 3.8)
project(srm27_nav_tools)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_test REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter Development.Module)
find_package(pybind11 REQUIRED)

ament_get_python_install_dir(python_dir)
ament_environment_hooks("env-hooks/guard.dsv.in")
pybind11_add_module(_srm27_guard NO_EXTRAS src/guard_geometry.cpp)
target_compile_features(_srm27_guard PRIVATE cxx_std_17)
install(TARGETS _srm27_guard LIBRARY DESTINATION ${python_dir})

install(PROGRAMS
  scripts/gimbal_joint_state_relay.py
  scripts/gimbal_spin_gate.py
  scripts/cloud_avoidance.py
  scripts/simulation_ground_truth_odometry.py
  scripts/srm_minco_real_preflight.py
  scripts/srm_regression_metadata.py
  scripts/srm_speed_limits_check.py
  scripts/srm_velocity_monitor.py
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES
  scripts/cloud_motion.py
  scripts/predictive_guard.py
  scripts/srm_minco_avoidance.py
  scripts/srm_nav_pose_math.py
  scripts/srm_robot_description.py
  scripts/srm_speed_limits.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_program(SRM27_PYTHON3_EXECUTABLE NAMES python3 REQUIRED)
  ament_add_test(test_guard_geometry
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND ${SRM27_PYTHON3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_guard_geometry.py
    OUTPUT_FILE ${CMAKE_CURRENT_BINARY_DIR}/test_guard_geometry.txt
    ENV PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR}:$ENV{PYTHONPATH} OPENBLAS_NUM_THREADS=1
  )
  ament_add_test(test_speed_limits
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND ${SRM27_PYTHON3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_speed_limits.py
    OUTPUT_FILE ${CMAKE_CURRENT_BINARY_DIR}/test_speed_limits.txt
    ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/scripts:$ENV{PYTHONPATH}
  )
  ament_add_test(test_gimbal_spin_gate
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND ${SRM27_PYTHON3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_gimbal_spin_gate.py
    OUTPUT_FILE ${CMAKE_CURRENT_BINARY_DIR}/test_gimbal_spin_gate.txt
  )
endif()

ament_package()
