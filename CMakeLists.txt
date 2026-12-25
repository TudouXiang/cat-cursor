cmake_minimum_required(VERSION 3.19)
project(CatCursor LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Qt6 6.8 REQUIRED COMPONENTS Widgets Multimedia)
qt_standard_project_setup(REQUIRES 6.8)
find_package(X11 REQUIRED COMPONENTS Xi Xext)

qt_add_executable(cat-cursor
    src/main.cpp
    src/engine.cpp
    src/engine.h
    src/geometry.h
    src/yarn.cpp
    src/yarn.h

    src/animation/controller.cpp
    src/animation/controller.h
    src/animation/gesture.cpp
    src/animation/gesture.h
    src/animation/pose.cpp
    src/animation/pose.h

    src/render/effects.cpp
    src/render/painting.cpp
    src/render/painting.h
    src/render/rig.cpp
    src/render/rig.h
    src/render/surface.cpp
    src/render/surface.h
)
target_include_directories(cat-cursor PRIVATE src)
target_link_libraries(cat-cursor PRIVATE
    Qt6::Widgets
    Qt6::Multimedia
    X11::Xext
    X11::X11
    X11::Xi
)

qt_add_resources(cat-cursor animation
    PREFIX "/"
    FILES
        upstream/icon.svg
        upstream/motion.bin
        upstream/sounds/drop.wav
        upstream/sounds/fall.wav
        upstream/sounds/meow1.wav
        upstream/sounds/meow2.wav
        upstream/sounds/meow3.wav
        upstream/sounds/meow4.wav
        upstream/sounds/mew1.wav
        upstream/sounds/mew2.wav
        upstream/sounds/pat.wav
        upstream/sounds/pats.wav
        upstream/sounds/purr.wav
        upstream/sounds/roll.wav
        upstream/sounds/rub.wav
        upstream/sounds/sleep.wav
)
