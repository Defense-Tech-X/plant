cmake_minimum_required(VERSION 3.21)
project(plant LANGUAGES CXX)

add_library(plant STATIC
    Plant.cpp
    io/ControllerChannel.cpp
    io/PointsReader.cpp
    io/ObservationChannel.cpp
    io/SessionLog.cpp
    io/TrackResetRequest.cpp
    estimate/PointShift.cpp
    estimate/VisualVertical.cpp
    model/PlantModel.cpp
)
target_include_directories(plant PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../vision
)
target_link_libraries(plant PUBLIC hid setupapi winmm)
target_compile_features(plant PUBLIC cxx_std_20)
if(MSVC)
    target_compile_options(plant PRIVATE /W4 /permissive- /utf-8)
endif()
target_compile_definitions(plant PUBLIC UNICODE _UNICODE NOMINMAX)
