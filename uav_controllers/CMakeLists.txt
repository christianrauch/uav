cmake_minimum_required(VERSION 3.28)
project(uav_controllers)

# Default to an optimised build. The controllers and drivers run in the real-time control loop.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Choose the type of build." FORCE)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
  add_compile_options(-Werror)
  add_link_options("-Wl,-z,defs")
  add_link_options("-Wl,--no-allow-shlib-undefined")
endif()

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED On)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(controller_interface REQUIRED)
find_package(generate_parameter_library REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(urdfdom_headers REQUIRED)
find_package(control_toolbox REQUIRED)
find_package(imu_filter_madgwick REQUIRED)
find_package(trajectory_msgs REQUIRED)

add_library(control_allocation_wrench SHARED
  src/control_allocation_wrench.cpp
)
target_link_libraries(control_allocation_wrench PUBLIC
  control_allocation_wrench_parameters
  controller_interface::controller_interface
  ${geometry_msgs_TARGETS}
  realtime_tools::realtime_tools
  Eigen3::Eigen
  urdfdom_headers::urdfdom_headers
)
target_compile_definitions(control_allocation_wrench PRIVATE EIGEN_INITIALIZE_MATRICES_BY_NAN)

generate_parameter_library(
  control_allocation_wrench_parameters
  parameters/control_allocation_wrench_parameters.yaml
)

add_library(control_allocation_simple SHARED
  src/control_allocation_simple.cpp
)
target_link_libraries(control_allocation_simple PUBLIC
  control_allocation_simple_parameters
  controller_interface::controller_interface
  ${geometry_msgs_TARGETS}
  realtime_tools::realtime_tools
  Eigen3::Eigen
  urdfdom_headers::urdfdom_headers
)
target_compile_definitions(control_allocation_simple PRIVATE EIGEN_INITIALIZE_MATRICES_BY_NAN)

generate_parameter_library(
  control_allocation_simple_parameters
  parameters/control_allocation_simple_parameters.yaml
)

add_library(controller_angular_velocity_pid SHARED
  src/controller_angular_velocity_pid.cpp
)
target_link_libraries(controller_angular_velocity_pid PUBLIC
  controller_angular_velocity_pid_parameters
  controller_interface::controller_interface
  ${geometry_msgs_TARGETS}
  realtime_tools::realtime_tools
  control_toolbox::control_toolbox
  ${control_msgs_TARGETS}
)

generate_parameter_library(
  controller_angular_velocity_pid_parameters
  parameters/controller_angular_velocity_pid_parameters.yaml
)

add_library(controller_orientation_pid SHARED
  src/controller_orientation_pid.cpp
)
target_link_libraries(controller_orientation_pid PUBLIC
  controller_orientation_pid_parameters
  controller_interface::controller_interface
  ${geometry_msgs_TARGETS}
  realtime_tools::realtime_tools
  control_toolbox::control_toolbox
  Eigen3::Eigen
  ${control_msgs_TARGETS}
)

generate_parameter_library(
  controller_orientation_pid_parameters
  parameters/controller_orientation_pid_parameters.yaml
)

add_library(controller_attitude_pid SHARED
  src/controller_attitude_pid.cpp
)
target_link_libraries(controller_attitude_pid PUBLIC
  controller_attitude_pid_parameters
  controller_interface::controller_interface
  ${geometry_msgs_TARGETS}
  realtime_tools::realtime_tools
  Eigen3::Eigen
  ${control_msgs_TARGETS}
)

generate_parameter_library(
  controller_attitude_pid_parameters
  parameters/controller_attitude_pid_parameters.yaml
)

add_library(mode_attitude SHARED
  src/mode_attitude.cpp
)
target_link_libraries(mode_attitude PUBLIC
  mode_attitude_parameters
  controller_interface::controller_interface
  Eigen3::Eigen
)

generate_parameter_library(
  mode_attitude_parameters
  parameters/mode_attitude_parameters.yaml
)

add_library(fusion_madgwick SHARED
  src/fusion_madgwick.cpp
)
target_link_libraries(fusion_madgwick PUBLIC
  fusion_madgwick_parameters
  controller_interface::controller_interface
  hardware_interface::hardware_interface
  Eigen3::Eigen
  urdfdom_headers::urdfdom_headers
  imu_filter_madgwick::imu_filter_madgwick
)

generate_parameter_library(
  fusion_madgwick_parameters
  parameters/fusion_madgwick_parameters.yaml
)

add_library(controller_position_pid SHARED
  src/controller_position_pid.cpp
)
target_link_libraries(controller_position_pid PUBLIC
  controller_position_pid_parameters
  controller_interface::controller_interface
  ${trajectory_msgs_TARGETS}
  realtime_tools::realtime_tools
  Eigen3::Eigen
)

generate_parameter_library(
  controller_position_pid_parameters
  parameters/controller_position_pid_parameters.yaml
)

add_library(mode_position SHARED
  src/mode_position.cpp
)
target_link_libraries(mode_position PUBLIC
  mode_position_parameters
  controller_interface::controller_interface
  Eigen3::Eigen
)

generate_parameter_library(
  mode_position_parameters
  parameters/mode_position_parameters.yaml
)

pluginlib_export_plugin_description_file(controller_interface uav_controllers_plugin.xml)

install(TARGETS
  control_allocation_wrench
  control_allocation_wrench_parameters
  control_allocation_simple
  control_allocation_simple_parameters
  controller_angular_velocity_pid
  controller_angular_velocity_pid_parameters
  controller_orientation_pid
  controller_orientation_pid_parameters
  controller_attitude_pid
  controller_attitude_pid_parameters
  mode_attitude
  mode_attitude_parameters
  fusion_madgwick
  fusion_madgwick_parameters
  controller_position_pid
  controller_position_pid_parameters
  mode_position
  mode_position_parameters
  EXPORT ${PROJECT_NAME}Targets
  LIBRARY DESTINATION lib
)

ament_export_targets(${PROJECT_NAME}Targets HAS_LIBRARY_TARGET)
ament_export_dependencies(controller_interface geometry_msgs realtime_tools Eigen3 urdfdom_headers)

if(BUILD_TESTING)
  set(ament_cmake_clang_format_CONFIG_FILE "${CMAKE_SOURCE_DIR}/../.clang-format")
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  # disable uncrustify
  set(ament_cmake_uncrustify_FOUND TRUE)
  # disable xmllint
  set(ament_cmake_xmllint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_position_controller test/test_position_controller.cpp)
  target_include_directories(test_position_controller PRIVATE src)
  target_link_libraries(test_position_controller Eigen3::Eigen)

  ament_add_gtest(test_setpoint_shaping test/test_setpoint_shaping.cpp)
  target_include_directories(test_setpoint_shaping PRIVATE src)
  target_link_libraries(test_setpoint_shaping Eigen3::Eigen)
endif()

ament_package()
