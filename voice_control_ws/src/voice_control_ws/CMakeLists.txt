cmake_minimum_required(VERSION 3.8)
project(voice_control_ws)

find_package(ament_cmake REQUIRED)
install(PROGRAMS scripts/voice_control_node.py DESTINATION lib/${PROJECT_NAME} RENAME voice_control_node)
install(DIRECTORY scripts/voice_workflow DESTINATION lib/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
)
ament_package()
