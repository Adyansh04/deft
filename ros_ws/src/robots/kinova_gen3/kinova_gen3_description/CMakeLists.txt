cmake_minimum_required(VERSION 3.22)
project(kinova_gen3_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config meshes urdf DESTINATION share/${PROJECT_NAME})

ament_package()
