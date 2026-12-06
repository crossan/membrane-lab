cmake_minimum_required(VERSION 3.22)
project(membrane_lab VERSION 0.10.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

# Apple Silicon only: build arm64 on macOS. The Audio Unit's wrapper is
# partly Objective-C++.
if(APPLE)
  set(CMAKE_OSX_ARCHITECTURES arm64 CACHE STRING "" FORCE)
  enable_language(OBJC OBJCXX)
endif()

option(MEMBRANE_FAST_MATH "Build the renderer with -ffast-math" OFF)

# The DSP core: header-only, no plugin or I/O code, shared by every target.
add_library(membrane_dsp INTERFACE)
target_include_directories(membrane_dsp INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/dsp/include)
target_compile_options(membrane_dsp INTERFACE
  $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wall -Wextra>)

add_executable(membrane-render render/main.cpp)
target_link_libraries(membrane-render PRIVATE membrane_dsp)
if(MEMBRANE_FAST_MATH)
  target_compile_options(membrane-render PRIVATE -ffast-math)
endif()

enable_testing()
add_executable(membrane-tests tests/test_membrane.cpp)
target_link_libraries(membrane-tests PRIVATE membrane_dsp)
add_test(NAME membrane-tests COMMAND membrane-tests)

# Phase 2: the CLAP plugin. Fetches the CLAP SDK and clap-helpers at configure time.
option(MEMBRANE_BUILD_PLUGIN "Build the Membrane CLAP plugin" ON)
if(MEMBRANE_BUILD_PLUGIN)
  add_subdirectory(plugin)
endif()
