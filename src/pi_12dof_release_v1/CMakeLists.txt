cmake_minimum_required(VERSION 3.8)

project(pi_12dof_release_v1)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch meshes mjcf urdf worlds
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
