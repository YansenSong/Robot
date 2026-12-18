cmake_minimum_required(VERSION 3.10)
project(s21c_ultrasonic)

find_package(ament_cmake REQUIRED)

install(PROGRAMS s21c_ultrasonic_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME s21c_ultrasonic_node)
install(FILES s21c_serial_check.py DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
