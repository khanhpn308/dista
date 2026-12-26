cmake_minimum_required(VERSION 3.22.1)
project(dista_core LANGUAGES C CXX)

include(FetchContent)

option(DISTA_BUILD_TESTS "Build Linux host GoogleTest unit & golden tests" ON)
option(DISTA_ENABLE_SANITIZERS "Enable ASan + UBSan on Linux host builds" OFF)

set(CMAKE_POSITION_INDEPENDENT_CODE ON)

set(PFFFT_USE_TYPE_FLOAT ON CACHE BOOL "" FORCE)
set(PFFFT_USE_TYPE_DOUBLE OFF CACHE BOOL "" FORCE)
set(PFFFT_USE_FFTPACK OFF CACHE BOOL "" FORCE)
set(PFFFT_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(PFFFT_BUILD_BENCHMARKS OFF CACHE BOOL "" FORCE)
set(PFFFT_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(INSTALL_PFFFT OFF CACHE BOOL "" FORCE)

FetchContent_Declare(
  pffft
  GIT_REPOSITORY https://github.com/marton78/pffft.git
  GIT_TAG c136dfb36314058c8e2fcbca5cd5a113b083ea26
)
FetchContent_MakeAvailable(pffft)

# Disable all Eigen sub-builds before FetchContent_MakeAvailable(eigen).
set(EIGEN_BUILD_TESTING OFF CACHE BOOL "" FORCE)
set(EIGEN_BUILD_DOC OFF CACHE BOOL "" FORCE)
set(EIGEN_BUILD_BLAS OFF CACHE BOOL "" FORCE)
set(EIGEN_BUILD_LAPACK OFF CACHE BOOL "" FORCE)
set(EIGEN_BUILD_DEMOS OFF CACHE BOOL "" FORCE)
set(EIGEN_BUILD_BTL OFF CACHE BOOL "" FORCE)
set(EIGEN_BUILD_PKGCONFIG OFF CACHE BOOL "" FORCE)
set(BUILD_TESTING OFF CACHE BOOL "" FORCE)

FetchContent_Declare(
  eigen
  GIT_REPOSITORY https://gitlab.com/libeigen/eigen.git
  GIT_TAG bc3b39870ecb690a623a3f49149a358b95c5781d
  GIT_SHALLOW TRUE
)
FetchContent_MakeAvailable(eigen)

add_library(dista_core STATIC
  src/chirp_generator.cpp
  src/clipping_detector.cpp
  src/sonar_dsp.cpp
  src/wav_writer.cpp
  src/vio/so3.cpp
  src/vio/camera_model.cpp
  src/vio/imu_preintegration.cpp
  src/vio/vision_klt.cpp
  src/vio/planar_homography.cpp
  src/vio/vio_frontend.cpp
  src/swf/swf_factors.cpp
  src/swf/swf_backend.cpp
  src/swf/adaptive_eskf.cpp
  src/measurement/session_measurement.cpp
)

target_include_directories(dista_core
  PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  SYSTEM PRIVATE
    ${pffft_SOURCE_DIR}/include
)

target_link_libraries(dista_core
  PRIVATE
    PFFFT::PFFFT
)
target_include_directories(dista_core
  SYSTEM PUBLIC
    ${eigen_SOURCE_DIR}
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
