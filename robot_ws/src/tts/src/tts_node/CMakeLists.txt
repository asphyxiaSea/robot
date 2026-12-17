cmake_minimum_required(VERSION 3.8)
project(tts_node)

find_package(ament_cmake REQUIRED)
install(PROGRAMS scripts/tts_node.py DESTINATION lib/${PROJECT_NAME} RENAME tts_node)
install(FILES ../../scripts/aishell3.py DESTINATION lib/${PROJECT_NAME})
ament_package()
