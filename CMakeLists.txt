cmake_minimum_required(VERSION 3.16)
project(AirHockey LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

file(GLOB GAME_SRC CONFIGURE_DEPENDS src/*.cpp)
list(REMOVE_ITEM GAME_SRC ${CMAKE_CURRENT_SOURCE_DIR}/src/main.cpp)

if(WIN32)
    set(PLATFORM_DIR lib/windows)
    set(LIB_SRC
        ${PLATFORM_DIR}/fssimplewindow.cpp
        ${PLATFORM_DIR}/yssimplesound.cpp)
    set(PLATFORM_LIBS opengl32 glu32 gdi32 user32 imm32 winmm dsound kernel32)
elseif(APPLE)
    enable_language(OBJC)
    set(PLATFORM_DIR lib/macosx)
    set(LIB_SRC
        ${PLATFORM_DIR}/fssimplewindowcpp.cpp
        ${PLATFORM_DIR}/fssimplewindowobjc.m
        ${PLATFORM_DIR}/yssimplesound.cpp
        ${PLATFORM_DIR}/yssimplesound_macosx_objc.m)
    set(PLATFORM_LIBS
        "-framework OpenGL" "-framework Cocoa" "-framework Foundation" "-framework AVFoundation")
elseif(UNIX)
    find_package(X11 REQUIRED)
    find_package(OpenGL REQUIRED)
    find_package(ALSA REQUIRED)
    find_package(Threads REQUIRED)
    set(PLATFORM_DIR lib/linux)
    set(LIB_SRC
        ${PLATFORM_DIR}/fssimplewindow.cpp
        ${PLATFORM_DIR}/yssimplesound.cpp)
    set(PLATFORM_LIBS X11::X11 OpenGL::GL OpenGL::GLU ALSA::ALSA Threads::Threads)
else()
    message(FATAL_ERROR "Unsupported OS: build on Windows, macOS or Linux")
endif()

list(APPEND LIB_SRC lib/ysglfontdata.c)
set_source_files_properties(lib/ysglfontdata.c PROPERTIES LANGUAGE CXX)

add_library(core OBJECT ${GAME_SRC} ${LIB_SRC})
target_include_directories(core PUBLIC src ${PLATFORM_DIR} lib)
target_link_libraries(core PUBLIC ${PLATFORM_LIBS})

add_executable(airhockey src/main.cpp)
target_link_libraries(airhockey PRIVATE core)

add_custom_target(run
    COMMAND airhockey
    DEPENDS airhockey
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    USES_TERMINAL)

file(GLOB TEST_SRC CONFIGURE_DEPENDS tests/*.cpp)
foreach(test_file ${TEST_SRC})
    get_filename_component(test_name ${test_file} NAME_WE)
    add_executable(${test_name} EXCLUDE_FROM_ALL ${test_file})
    target_link_libraries(${test_name} PRIVATE core)
    add_custom_target(run_${test_name}
        COMMAND ${test_name}
        DEPENDS ${test_name}
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
        USES_TERMINAL)
endforeach()
