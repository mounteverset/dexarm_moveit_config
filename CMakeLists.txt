cmake_minimum_required(VERSION 3.16)
project(dexarm_moveit_config)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)

add_library(dexarm_kinematics_plugin SHARED src/dexarm_kinematics_plugin.cpp)
target_compile_features(dexarm_kinematics_plugin PRIVATE cxx_std_20)
target_compile_options(dexarm_kinematics_plugin PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(dexarm_kinematics_plugin PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(dexarm_kinematics_plugin
  Eigen3
  geometry_msgs
  moveit_core
  moveit_msgs
  pluginlib
  rclcpp
)
pluginlib_export_plugin_description_file(moveit_core dexarm_kinematics_plugin.xml)

install(TARGETS dexarm_kinematics_plugin DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(FILES .setup_assistant README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_dexarm_kinematics test/test_dexarm_kinematics.cpp)
  target_compile_features(test_dexarm_kinematics PRIVATE cxx_std_20)
  target_compile_options(test_dexarm_kinematics PRIVATE -Wall -Wextra -Wpedantic)
  target_include_directories(test_dexarm_kinematics PRIVATE include)

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(moveit_demo test/test_moveit_demo.py TIMEOUT 65)
endif()

ament_package()
