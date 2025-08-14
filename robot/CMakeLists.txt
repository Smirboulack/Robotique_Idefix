set(CMAKE_TRY_COMPILE_TARGET_TYPE "STATIC_LIBRARY")

cmake_minimum_required(VERSION 3.00)  # CMake version check
project(idefix)               # Create project "simple_example"
set(CMAKE_CXX_STANDARD 17)            # Enable c++17 standard

set(CMAKE_C_COMPILER "arm-linux-gnueabi-gcc")
set(CMAKE_CC_COMPILER "arm-linux-gnueabi-gcc")
set(CMAKE_CXX_COMPILER "arm-linux-gnueabi-g++")

link_libraries("-static")

find_package(ev3dev)

include_directories("../vendor/glm/")
include_directories("../control/")
include_directories("../vendor/networking/include")
include_directories("../vendor/encoding/include")
include_directories("../vendor/networking/srcs")
include_directories("../vendor/encoding/srcs")


# Add executable target with source files listed in SOURCE_FILES variable
add_executable(idefix main.cpp)
target_link_libraries(idefix ev3dev::ev3dev)
