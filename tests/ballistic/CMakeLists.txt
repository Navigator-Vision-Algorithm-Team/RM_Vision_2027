cmake_minimum_required(VERSION 3.16)
project(ballistic_check LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

get_filename_component(REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)

add_executable(ballistic_test
    ballistic_test.cpp
    ${REPO_ROOT}/tools/trajectory.cpp)
target_include_directories(ballistic_test PRIVATE ${REPO_ROOT})

enable_testing()
add_test(NAME ballistic COMMAND ballistic_test)
