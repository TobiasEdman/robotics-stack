cmake_minimum_required(VERSION 3.8)
project(uav_description)

find_package(ament_cmake REQUIRED)

# As ugv_description does: install the versioned placeholder directories under
# share/. Each directory contains a .gitkeep until its first real asset lands.
install(
  DIRECTORY urdf meshes launch config rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
