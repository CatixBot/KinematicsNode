cmake_minimum_required(VERSION 3.15)
project(catix_kinematics)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(catix_messages REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

add_library(leg_kinematics STATIC src/Kinematics.cpp)
target_compile_features(leg_kinematics PUBLIC cxx_std_17)
target_include_directories(leg_kinematics PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_library(crawl_gait STATIC src/gait/CrawlGait.cpp src/gait/Locomotion.cpp)
target_link_libraries(crawl_gait PUBLIC leg_kinematics)

add_executable(kinematics_node src/nodes/KinematicsNode.cpp src/nodes/JointConfiguration.cpp)
target_link_libraries(kinematics_node leg_kinematics)
ament_target_dependencies(kinematics_node rclcpp catix_messages trajectory_msgs)

add_executable(locomotion_node src/nodes/LocomotionNode.cpp src/nodes/JointConfiguration.cpp)
target_link_libraries(locomotion_node crawl_gait)
ament_target_dependencies(locomotion_node rclcpp catix_messages trajectory_msgs)

add_executable(cmd_vel_adapter src/nodes/CmdVelAdapter.cpp)
target_compile_features(cmd_vel_adapter PRIVATE cxx_std_17)
ament_target_dependencies(cmd_vel_adapter rclcpp catix_messages geometry_msgs)

install(TARGETS leg_kinematics crawl_gait ARCHIVE DESTINATION lib)
install(TARGETS kinematics_node locomotion_node cmd_vel_adapter DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_export_include_directories(include)
ament_export_libraries(crawl_gait leg_kinematics)

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_leg_kinematics test/kinematics/test_kinematics.cpp)
  target_link_libraries(test_leg_kinematics PRIVATE leg_kinematics)
  add_test(NAME leg_kinematics COMMAND test_leg_kinematics)

  add_executable(test_crawl_gait test/gait/test_crawl_gait.cpp)
  target_link_libraries(test_crawl_gait PRIVATE crawl_gait)
  add_test(NAME crawl_gait COMMAND test_crawl_gait)

  add_executable(test_locomotion test/gait/test_locomotion.cpp)
  target_link_libraries(test_locomotion PRIVATE crawl_gait)
  add_test(NAME locomotion COMMAND test_locomotion)

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(ros_nodes test/test_ros_nodes.py TIMEOUT 120)
  ament_add_pytest_test(cmd_vel_adapter_test test/test_cmd_vel_adapter.py TIMEOUT 90)
endif()

ament_package()
