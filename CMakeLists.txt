cmake_minimum_required(VERSION 3.16)
project(dronesim C)

set(CMAKE_C_STANDARD 99)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_C_FLAGS_RELEASE "-O2")

# Core library with the API from src/sim.h
add_library(dronesim_core STATIC src/sim.c src/cfg.c src/replay.c)
target_include_directories(dronesim_core PUBLIC src)
target_link_libraries(dronesim_core PUBLIC m)
target_compile_options(dronesim_core PRIVATE -Wall -Wextra)

add_executable(dronesim src/cli.c)
target_link_libraries(dronesim PRIVATE dronesim_core)
target_compile_options(dronesim PRIVATE -Wall -Wextra)

enable_testing()
add_test(NAME failures COMMAND sh ${CMAKE_SOURCE_DIR}/tests/failures.sh $<TARGET_FILE:dronesim>)
add_test(NAME scenarios COMMAND sh ${CMAKE_SOURCE_DIR}/tests/scenarios.sh $<TARGET_FILE:dronesim>)
