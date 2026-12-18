cmake_minimum_required(VERSION 3.10)
project(mid360_bringup)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(livox_ros_driver2 REQUIRED)

add_executable(mid360_nav_cloud src/nav_cloud.cpp)
target_compile_features(mid360_nav_cloud PRIVATE cxx_std_17)
ament_target_dependencies(mid360_nav_cloud rclcpp sensor_msgs livox_ros_driver2)
install(TARGETS mid360_nav_cloud DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config rviz DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

ament_package()
