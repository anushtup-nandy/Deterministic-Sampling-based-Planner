foreach(ex 01_rrt_r2 02_dprm_se2 03_digest_regression)
    add_executable(example_${ex} ${ex}.cpp)
    target_link_libraries(example_${ex} PRIVATE detplan)
endforeach()
