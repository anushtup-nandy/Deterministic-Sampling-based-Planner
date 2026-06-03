cmake_minimum_required(VERSION 3.20)

project(detplan
    VERSION 0.1.0
    LANGUAGES CXX
    DESCRIPTION "Deterministic Sampling-based motion planner")

# Cpp - portable 
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# OPTIONS
option(DETPLAN_BUILD_TESTS "Build unit & determinism tests" ON)
option(DETPLAN_BUILD_BENCHMARKS "Build Google Benchmark targets" OFF)
option(DETPLAN_BUILD_BINDING "Build nanobind python bindings" OFF)
option(DETPLAN_BUILD_ADAPTERS "Build optional adapters (FCL)" OFF)

# FP-flag enforcement
include(cmake/CompilerFlags.cmake)

# Library Target
add_subdirectory(src)

# optional targets
if (DETPLAN_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

if (DETPLAN_BUILD_BENCHMARKS)
    add_subdirectory(benchmarks)
endif()

if (DETPLAN_BUILD_BINDING)
    add_subdirectory(bindings)
endif()

if (DETPLAN_BUILD_ADAPTERS)
    add_subdirectory(adapters)
endif()

# FP warning flags cnake/CompilerFlags.cmake
function(detplan_apply_flags target)
    if (MSVC)
        target_compile_options(${target} PRIVATE
        /W4 /WX
        /fp:precise
        )
    else()
        # GCC / Clang
        target_compile_options(${target} PRIVATE
        -Wall -Wextra -Wpedantic -Werror
        -ffp-contract=off 
        -fno-fast-math
        )
    endif()
endfunction()

# src/CMakeLists.txt
add_library(detplan STATIC
    # portable no <random> distribute
    prng/portable_mt19937.cpp 
    prng/uniform_real.cpp 
    sampling/halton.cpp 
    nn/kd_tree.cpp 
    spaces/real_vector_space.cpp
    spaces/se2_space.cpp 
    planners/dprm_star.cpp
    planners/rrt_connect.cpp 
    hash/quantise.cpp 
    hash/digest.cpp 
)

# public headers 
target_include_directories(detplan 
    PUBLIC 
    $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include> 
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    
    PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
)

detplan_apply_flags(detplan)

# include rules 
include(GNUInstallDirs)
install(TARGETS detplan 
    EXPORT detplanTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR} 
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
)
install(DIRECTORY ${PROJECT_SOURCE_DIR}/include/detplan
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)
install(EXPORT detplanTargets
    FILE detplanConfig.cmake 
    NAMESPACE detplan:: 
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/detplan 
)

# tests/CMakeLists.txt 
include(FetchContent)

FetchContent_Declare(
    googletest 
    GIT_REPOSITORY https://github.com/google/googletest.git 
    GIT_TAG v1.14.0
)
FetchContent_MakeAvailable(googletest)

function(detplan_add_test(name))
    add_executable(${name} ${name}.cpp)
    target_link_libraries(${name} PRIVATE detplan GTest::gtest_main)
    add_test(NAME ${name} COMMAND ${name})
endfunction()

detplan_add_test(test_prng_portability)
detplan_add_test(test_halton_determinism)
detplan_add_test(test_quantise)  
detplan_add_test(test_headline_property)
detplan_add_test(test_golden_master)
detplan_add_test(test_metamorphic)
detplan_add_test(test_rrt_connect)
detplan_add_test(test_dprm_star)
