include(FetchContent)

FetchContent_Declare(
  googletest
  GIT_REPOSITORY https://github.com/google/googletest.git
  GIT_TAG 063de7e9578f82b369302001269680b4b1553359
)
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)

add_executable(dista_core_tests core_tests.cpp session_measurement_test.cpp)
target_link_libraries(dista_core_tests PRIVATE dista_core GTest::gtest_main)
target_compile_options(dista_core_tests PRIVATE -Wall -Wextra -Wpedantic)
add_test(NAME dista_core_tests COMMAND dista_core_tests)

add_executable(dista_golden_tests golden_tests.cpp)
target_link_libraries(dista_golden_tests PRIVATE dista_core GTest::gtest_main)
target_compile_options(dista_golden_tests PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(
  dista_golden_tests
  PRIVATE
    DISTA_GOLDEN_PATH="${CMAKE_SOURCE_DIR}/../research/golden_vectors/module_d_chirp_48k.json"
    DISTA_MODULE_A_GOLDEN_PATH="${CMAKE_SOURCE_DIR}/../research/golden_vectors/module_a_dsp_48k.json"
    DISTA_MODULE_B_GOLDEN_PATH="${CMAKE_SOURCE_DIR}/../research/golden_vectors/module_b_vio_frontend.json"
    DISTA_MODULE_C_GOLDEN_PATH="${CMAKE_SOURCE_DIR}/../research/golden_vectors/module_c_swf_backend.json"
)
add_test(NAME dista_golden_tests COMMAND dista_golden_tests)
