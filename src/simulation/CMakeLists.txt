cmake_minimum_required(VERSION 3.8)
project(simulation)

find_package(ament_cmake REQUIRED)
find_package(gazebo_dev REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(livox_ros_driver2 REQUIRED)
add_library(mid360_plugin SHARED gazebo/plugins/mid360_plugin.cpp)
target_compile_features(mid360_plugin PRIVATE cxx_std_17)
target_include_directories(mid360_plugin PRIVATE ${gazebo_dev_INCLUDE_DIRS})
target_link_libraries(mid360_plugin ${gazebo_dev_LIBRARIES})
ament_target_dependencies(mid360_plugin gazebo_ros rclcpp sensor_msgs livox_ros_driver2)
add_library(mid360_imu_plugin SHARED gazebo/plugins/mid360_imu_plugin.cpp)
target_compile_features(mid360_imu_plugin PRIVATE cxx_std_17)
target_include_directories(mid360_imu_plugin PRIVATE ${gazebo_dev_INCLUDE_DIRS})
target_link_libraries(mid360_imu_plugin ${gazebo_dev_LIBRARIES})
ament_target_dependencies(mid360_imu_plugin gazebo_ros rclcpp sensor_msgs)
install(TARGETS mid360_plugin mid360_imu_plugin LIBRARY DESTINATION lib)

install(PROGRAMS gazebo/scripts/spawn_robot.py DESTINATION lib/${PROJECT_NAME})
# Keep launch files in the conventional installed share/<package>/launch path,
# while the source tree groups them with the Gazebo resources.
install(DIRECTORY gazebo/launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY robot DESTINATION share/${PROJECT_NAME})
install(DIRECTORY gazebo/worlds DESTINATION share/${PROJECT_NAME}/gazebo)

if(BUILD_TESTING)
  enable_testing()
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME turtlebot4_model
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_turtlebot4_model.py)
  add_executable(mid360_model_test test/test_mid360_model.cpp)
  target_compile_features(mid360_model_test PRIVATE cxx_std_17)
  add_test(NAME mid360_measurement_model COMMAND mid360_model_test)
endif()

ament_package()
