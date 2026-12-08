cmake_minimum_required(VERSION 3.8)
project(asr_node)

find_package(ament_cmake REQUIRED)
install(PROGRAMS scripts/asr_node.py DESTINATION lib/${PROJECT_NAME} RENAME asr_node)
ament_package()
