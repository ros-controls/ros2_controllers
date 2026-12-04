cmake_minimum_required(VERSION 3.16)
project(swerve_drive_controller)

find_package(ros2_control_cmake REQUIRED)
set_compiler_options()
export_windows_symbols()

set(THIS_PACKAGE_INCLUDE_DEPENDS
  controller_interface
  generate_parameter_library
  geometry_msgs
  hardware_interface
  nav_msgs
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  tf2
  tf2_msgs
)

find_package(ament_cmake REQUIRED)
foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

generate_parameter_library(swerve_drive_controller_parameters
  src/swerve_drive_controller_parameter.yaml
)

add_library(swerve_drive_controller SHARED
  src/swerve_drive_controller.cpp
  src/kinematics.cpp
  src/odometry.cpp
)

target_include_directories(swerve_drive_controller PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/swerve_drive_controller>
)

target_link_libraries(swerve_drive_controller
  PUBLIC
    swerve_drive_controller_parameters
    controller_interface::controller_interface
    hardware_interface::hardware_interface
    pluginlib::pluginlib
    rclcpp::rclcpp
    rclcpp_lifecycle::rclcpp_lifecycle
    realtime_tools::realtime_tools
    tf2::tf2
    ${geometry_msgs_TARGETS}
    ${nav_msgs_TARGETS}
    ${tf2_msgs_TARGETS}
)

pluginlib_export_plugin_description_file(
  controller_interface
  swerve_drive_plugin.xml
)

install(
  DIRECTORY include/
  DESTINATION include/swerve_drive_controller
)

install(
  TARGETS
    swerve_drive_controller
    swerve_drive_controller_parameters
  EXPORT export_swerve_drive_controller
  RUNTIME DESTINATION bin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
)

ament_export_targets(export_swerve_drive_controller HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})

if(BUILD_TESTING)
  find_package(ament_cmake_gmock REQUIRED)
  find_package(controller_manager REQUIRED)
  find_package(ros2_control_test_assets REQUIRED)

  ament_add_gmock(test_odometry
    test/test_odometry.cpp
  )

  target_link_libraries(test_odometry
    swerve_drive_controller
  )

  ament_add_gmock(test_kinematics
    test/test_kinematics.cpp
  )

  target_link_libraries(test_kinematics
    swerve_drive_controller
  )

  ament_add_gmock(test_swerve_drive_controller
    test/test_swerve_drive_controller.cpp
  )

  target_link_libraries(test_swerve_drive_controller
    swerve_drive_controller
  )

  target_link_libraries(test_swerve_drive_controller
    controller_interface::controller_interface
    hardware_interface::hardware_interface
    rclcpp::rclcpp
    rclcpp_lifecycle::rclcpp_lifecycle
  )

  add_rostest_with_parameters_gmock(test_load_swerve_drive_controller
    test/test_load_swerve_drive_controller.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/test/config/test_swerve_drive_controller.yaml
  )

  target_link_libraries(test_load_swerve_drive_controller
    controller_manager::controller_manager
    ros2_control_test_assets::ros2_control_test_assets
  )

  target_compile_definitions(test_load_swerve_drive_controller PRIVATE
    TEST_FILES_DIRECTORY="${CMAKE_CURRENT_SOURCE_DIR}/test"
  )
endif()

ament_package()
