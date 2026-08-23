include(FetchContent)

set(BENCHMARK_ENABLE_TESTING OFF CACHE BOOL "" FORCE)
set(BENCHMARK_ENABLE_GTEST_TESTS OFF CACHE BOOL "" FORCE)
FetchContent_Declare(
    benchmark
    GIT_REPOSITORY https://github.com/google/benchmark.git
    GIT_TAG        v1.9.1
)
FetchContent_MakeAvailable(benchmark)

add_executable(bench_rrt_vs_dprm bench_rrt_vs_dprm.cpp)
target_link_libraries(bench_rrt_vs_dprm PRIVATE detplan benchmark::benchmark_main)
