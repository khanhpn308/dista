cmake_minimum_required(VERSION 3.22.1)
project(dista_logger_native LANGUAGES C CXX)

set(DISTA_BUILD_TESTS OFF CACHE BOOL "Disable host tests during Android build" FORCE)
set(DISTA_ENABLE_SANITIZERS OFF CACHE BOOL "Disable host sanitizers during Android build" FORCE)
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../../../../native-core ${CMAKE_CURRENT_BINARY_DIR}/native-core)

find_package(oboe REQUIRED CONFIG)

add_library(dista_logger_jni SHARED
  audio/oboe_sonar_logger.cpp
  audio/sonar_dsp_worker.cpp
  jni/native_audio_jni.cpp
  jni/native_vio_jni.cpp
  jni/session_measurement_jni.cpp
  vio/vio_frontend_worker.cpp
)

target_include_directories(dista_logger_jni
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
)

target_compile_features(dista_logger_jni PRIVATE cxx_std_17)
target_compile_options(dista_logger_jni PRIVATE
  -Wall
  -Wextra
  -Wpedantic
  -fvisibility=hidden
)

target_link_libraries(dista_logger_jni
  PRIVATE
    dista_core
    oboe::oboe
    log
)

target_link_options(dista_logger_jni PRIVATE
  -Wl,-z,max-page-size=16384
)
