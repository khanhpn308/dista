cmake_minimum_required(VERSION 3.22.1)
project(dista_core LANGUAGES CXX)

option(DISTA_BUILD_TESTS "Build Linux host GoogleTest unit & golden tests" ON)
option(DISTA_ENABLE_SANITIZERS "Enable ASan + UBSan on Linux host builds" OFF)

add_library(dista_core STATIC
  src/chirp_generator.cpp
  src/clipping_detector.cpp
  src/wav_writer.cpp
)

target_include_directories(dista_core
  PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_compile_features(dista_core PUBLIC cxx_std_17)
set_target_properties(dista_core PROPERTIES
  CXX_STANDARD_REQUIRED ON
  CXX_EXTENSIONS OFF
  POSITION_INDEPENDENT_CODE ON
)

target_compile_options(dista_core PRIVATE
  -Wall
  -Wextra
  -Wpedantic
  -Wshadow
  -Wconversion
  -Wnon-virtual-dtor
)

if(DISTA_ENABLE_SANITIZERS)
  if(ANDROID)
    message(FATAL_ERROR "Host ASan/UBSan flags are not valid for Android cross-builds")
  endif()
  target_compile_options(dista_core PUBLIC -fsanitize=address,undefined -fno-omit-frame-pointer)
  target_link_options(dista_core PUBLIC -fsanitize=address,undefined)
endif()

if(DISTA_BUILD_TESTS AND NOT ANDROID)
  enable_testing()
  add_subdirectory(tests)
endif()
