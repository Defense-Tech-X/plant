cmake_minimum_required(VERSION 3.21)
project(plant LANGUAGES CXX)

add_library(plant STATIC
    Plant.cpp
    io/ControllerChannel.cpp
    io/FlightSignal.cpp
    io/PointsReader.cpp
    io/ObservationChannel.cpp
    io/SessionLog.cpp
    io/TrackingRequest.cpp
    estimate/Camera.cpp
    estimate/HorizontalObserver.cpp
    estimate/MotionEstimator.cpp
    estimate/PictureMotion.cpp
    estimate/PointShift.cpp
    estimate/PushLearner.cpp
    estimate/StickTilt.cpp
    estimate/SceneSolver.cpp
    estimate/TakeoffScene.cpp
    estimate/VerticalObserver.cpp
    estimate/VisualVertical.cpp
    journal/JournalReader.cpp
    journal/JournalWriter.cpp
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

# Offline: the plant estimators over a recorded flight journal, next to the app that builds plant.
add_executable(replay
    replay/main.cpp
    replay/VerticalReplay.cpp
)
target_link_libraries(replay PRIVATE plant)
set_target_properties(replay PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR})
if(MSVC)
    target_compile_options(replay PRIVATE /W4 /permissive- /utf-8)
endif()
