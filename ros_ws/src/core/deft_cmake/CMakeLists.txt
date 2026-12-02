cmake_minimum_required(VERSION 3.22)
project(deft_cmake NONE)

find_package(ament_cmake REQUIRED)

ament_package(CONFIG_EXTRAS cmake/deft_cmake-extras.cmake)
