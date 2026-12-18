cmake_minimum_required(VERSION 3.15)
project(catix_kinematics)

find_package(ament_cmake REQUIRED)

add_library(leg_kinematics STATIC src/Kinematics.cpp)
target_compile_features(leg_kinematics PUBLIC cxx_std_17)
target_include_directories(leg_kinematics PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

install(TARGETS leg_kinematics ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)

ament_export_include_directories(include)
ament_export_libraries(leg_kinematics)

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_leg_kinematics test/kinematics/test_kinematics.cpp)
  target_link_libraries(test_leg_kinematics PRIVATE leg_kinematics)
  add_test(NAME leg_kinematics COMMAND test_leg_kinematics)
endif()

ament_package()
