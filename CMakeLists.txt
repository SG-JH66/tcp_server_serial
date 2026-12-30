cmake_minimum_required(VERSION 3.22.1)
project(tcp_server LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ZLIB REQUIRED)
find_package(Threads REQUIRED)

add_executable(tcp_server
        include/protocol.h
        include/serial.h
        include/server.h
        src/main.cpp
        src/protocol.cpp
        src/serial.cpp
        src/server.cpp)

target_include_directories(tcp_server PRIVATE include)
target_compile_options(tcp_server PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(tcp_server PRIVATE ZLIB::ZLIB Threads::Threads)
