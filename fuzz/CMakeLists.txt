# libFuzzer targets. Clang-only; pair with -DDETPLAN_SANITIZE=ON so the library
# is ASan/UBSan-instrumented too.
add_executable(fuzz_solve fuzz_solve.cpp)
target_link_libraries(fuzz_solve PRIVATE detplan)
target_compile_options(fuzz_solve PRIVATE -fsanitize=fuzzer)
target_link_options(fuzz_solve PRIVATE -fsanitize=fuzzer)
