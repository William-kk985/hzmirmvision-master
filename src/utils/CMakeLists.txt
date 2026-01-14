cmake_minimum_required(VERSION 3.16)

add_library(utils OBJECT 
    exiter.cpp
    extended_kalman_filter.cpp
    img_tools.cpp
    math_tools.cpp
    plotter.cpp
    trajectory.cpp
    ballistic_solver.cpp
    recorder.cpp
    logger.cpp
    pid.cpp
    crc.cpp
)
