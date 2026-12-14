cmake_minimum_required(VERSION 3.8)
project(v22_4310_urdf)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch meshes urdf textures
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
