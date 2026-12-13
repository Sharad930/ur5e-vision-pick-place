cmake_minimum_required(VERSION 3.8)
project(ur5e_shelf_pick)
find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch urdf worlds models
  DESTINATION share/${PROJECT_NAME}
)
install(PROGRAMS
  scripts/perception_node.py
  scripts/orchestrator_node.py
  scripts/collect_dataset.py
  DESTINATION lib/${PROJECT_NAME}
)
ament_package()
