cmake_minimum_required(VERSION 3.16)
project(motion_planning_cpp LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(MSVC)
  add_compile_options(/W4)
else()
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
if(MINGW)
  # self-contained binaries: no libstdc++/libgcc DLLs needed next to them
  add_link_options(-static -static-libgcc -static-libstdc++)
endif()

add_library(mp_core STATIC
  src/grid.cpp src/grid_search.cpp src/world3d.cpp src/linalg.cpp src/trajectory.cpp)
target_include_directories(mp_core PUBLIC include)
set_target_properties(mp_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

# Shared library loaded by the Python package through ctypes.
add_library(mpc SHARED src/capi.cpp)
target_link_libraries(mpc PRIVATE mp_core)
set_target_properties(mpc PROPERTIES PREFIX "lib"
  LIBRARY_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/python/mpcpp
  RUNTIME_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/python/mpcpp)
foreach(cfg DEBUG RELEASE RELWITHDEBINFO MINSIZEREL)
  set_target_properties(mpc PROPERTIES
    LIBRARY_OUTPUT_DIRECTORY_${cfg} ${CMAKE_SOURCE_DIR}/python/mpcpp
    RUNTIME_OUTPUT_DIRECTORY_${cfg} ${CMAKE_SOURCE_DIR}/python/mpcpp)
endforeach()

find_package(Threads REQUIRED)
add_executable(bench_grid apps/bench_grid.cpp)
target_link_libraries(bench_grid PRIVATE mp_core Threads::Threads)

enable_testing()
add_executable(mp_tests tests/cpp/test_main.cpp tests/cpp/test_grid.cpp tests/cpp/test_sampling.cpp
  tests/cpp/test_world.cpp tests/cpp/test_trajectory.cpp)
target_link_libraries(mp_tests PRIVATE mp_core)
add_test(NAME mp_tests COMMAND mp_tests)
