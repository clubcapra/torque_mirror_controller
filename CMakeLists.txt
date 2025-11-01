cmake_minimum_required(VERSION 3.8)
project(torque_mirror_controller)

find_package(ros2_control_cmake REQUIRED)

set_compiler_options()
export_windows_symbols()

set(THIS_PACKAGE_INCLUDE_DEPENDS
  builtin_interfaces
  rclcpp
  rclcpp_lifecycle
  controller_interface

  generate_parameter_library
  pluginlib
)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(backward_ros REQUIRED)
foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

# generate parameters
generate_parameter_library(torque_mirror_controller_parameters
  src/torque_mirror_controller_parameters.yaml
)

# add library and configure
add_library(torque_mirror_controller SHARED
  src/torque_mirror_controller.cpp
)
target_compile_features(torque_mirror_controller PUBLIC cxx_std_17)
target_include_directories(torque_mirror_controller PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/torque_mirror_controller>
)
target_link_libraries(torque_mirror_controller PUBLIC
  torque_mirror_controller_parameters
  controller_interface::controller_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  ${builtin_interfaces_TARGETS}
)
pluginlib_export_plugin_description_file(controller_interface torque_mirror_controller.xml)

# install directories
install(
  TARGETS 
    torque_mirror_controller
    torque_mirror_controller_parameters
  EXPORT export_torque_mirror_controller
  RUNTIME DESTINATION bin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
)

# export library
ament_export_targets(export_torque_mirror_controller HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})
ament_package()
