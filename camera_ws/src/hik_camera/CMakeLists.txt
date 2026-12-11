cmake_minimum_required(VERSION 3.8)
project(hik_camera)

find_package(ament_cmake REQUIRED)
install(PROGRAMS scripts/hik_camera_node.py DESTINATION lib/${PROJECT_NAME} RENAME hik_camera_node)
ament_package()
