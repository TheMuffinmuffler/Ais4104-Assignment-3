cmake_minimum_required(VERSION 4.0)
project(Ais4104_Assignment_3)

set(CMAKE_CXX_STANDARD 20)

add_executable(Ais4104_Assignment_3 main.cpp
        Functions.cpp
        Functions.h)
find_package(Eigen3 CONFIG REQUIRED)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
target_link_libraries(Ais4104_Assignment_3 Eigen3::Eigen)