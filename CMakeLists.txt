cmake_minimum_required(VERSION 3.10)

project(CameraFootprint)

set(CMAKE_CXX_STANDARD 17)

include_directories(include)

add_executable(app
    main.cpp
    src/camera_calculator.cpp
    src/geodetic_conv.cpp)