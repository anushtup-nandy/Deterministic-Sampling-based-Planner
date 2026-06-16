cmake_minimum_required(VERSION 3.20)

project(detplan
    VERSION 0.1.0
    LANGUAGES CXX
    DESCRIPTION "Deterministic sampling-based motion planner")

# C++17, portable, no compiler extensions.
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Options.
option(DETPLAN_BUILD_TESTS      "Build unit & determinism tests"  ON)
option(DETPLAN_BUILD_BENCHMARKS "Build Google Benchmark targets"  OFF)
option(DETPLAN_BUILD_BINDINGS   "Build nanobind Python bindings"  OFF)
option(DETPLAN_BUILD_ADAPTERS   "Build optional adapters (FCL)"   OFF)

# FP-flag enforcement: defines detplan_apply_flags(<target>).
include(cmake/CompilerFlags.cmake)

# Library target.
add_subdirectory(src)

# Optional targets. 
if(DETPLAN_BUILD_TESTS AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/tests/CMakeLists.txt")
    enable_testing()
    add_subdirectory(tests)
endif()

if(DETPLAN_BUILD_BENCHMARKS AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/benchmarks/CMakeLists.txt")
    add_subdirectory(benchmarks)
endif()

if(DETPLAN_BUILD_BINDINGS AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/bindings/CMakeLists.txt")
    add_subdirectory(bindings)
endif()

if(DETPLAN_BUILD_ADAPTERS AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/adapters/CMakeLists.txt")
    add_subdirectory(adapters)
endif()
