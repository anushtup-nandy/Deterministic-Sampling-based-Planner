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
option(DETPLAN_BUILD_EXAMPLES   "Build example programs"          OFF)
option(DETPLAN_BUILD_BENCHMARKS "Build Google Benchmark targets"  OFF)
option(DETPLAN_BUILD_BINDINGS   "Build nanobind Python bindings"  OFF)
option(DETPLAN_BUILD_ADAPTERS   "Build optional adapters (FCL)"   OFF)
option(DETPLAN_SANITIZE         "Build with AddressSanitizer + UBSan" OFF)
option(DETPLAN_BUILD_FUZZERS    "Build libFuzzer targets (Clang only)" OFF)
option(DETPLAN_DIFFERENTIAL     "Build OMPL differential-validity test" OFF)
option(DETPLAN_COVERAGE         "Build with coverage instrumentation" OFF)

# Sanitizers / coverage are applied directory-wide (here, before any target is
# defined) so the library, tests, and the FetchContent'd gtest are instrumented
# consistently -- ASan requires every linked object to agree on the runtime.
if(DETPLAN_SANITIZE)
    if(MSVC)
        message(WARNING "DETPLAN_SANITIZE unsupported on MSVC; ignoring.")
    else()
        add_compile_options(-fsanitize=address,undefined
                            -fno-omit-frame-pointer
                            -fno-sanitize-recover=all -g)
        add_link_options(-fsanitize=address,undefined)
    endif()
endif()

if(DETPLAN_COVERAGE)
    if(MSVC)
        message(WARNING "DETPLAN_COVERAGE unsupported on MSVC; ignoring.")
    else()
        add_compile_options(--coverage -O0 -g)
        add_link_options(--coverage)
    endif()
endif()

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

if(DETPLAN_BUILD_FUZZERS)
    add_subdirectory(fuzz)
endif()

if(DETPLAN_BUILD_EXAMPLES)
    add_subdirectory(examples)
endif()
