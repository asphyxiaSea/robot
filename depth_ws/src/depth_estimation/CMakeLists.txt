cmake_minimum_required(VERSION 3.8)
project(depth_estimation)

find_package(ament_cmake REQUIRED)
install(PROGRAMS scripts/depth_node.py DESTINATION lib/${PROJECT_NAME} RENAME depth_node)
ament_package()
