include(FetchContent)

FetchContent_Declare(
    googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG        v1.14.0
)
# Don't override the parent project's compiler/runtime settings.
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)

# Each test links the library + gtest. Concrete classes 
function(detplan_add_test name)
    add_executable(${name} ${name}.cpp)
    target_link_libraries(${name} PRIVATE detplan GTest::gtest_main)
    target_include_directories(${name} PRIVATE ${PROJECT_SOURCE_DIR}/src)
    add_test(NAME ${name} COMMAND ${name})
endfunction()

detplan_add_test(test_headline_property)
detplan_add_test(test_kd_tree_radius)
detplan_add_test(test_kd_tree_so2)
detplan_add_test(test_dprm_star)
detplan_add_test(test_se2_space)
detplan_add_test(test_metamorphic)
detplan_add_test(test_golden_master)
detplan_add_test(test_prng_portability)
detplan_add_test(test_halton_determinism)
detplan_add_test(test_sobol_determinism)
detplan_add_test(test_edge_cases)
detplan_add_test(test_world)
detplan_add_test(test_shortcut)
detplan_add_test(test_call_trace)
detplan_add_test(test_trajectory)
detplan_add_test(test_reeds_shepp)

# T1 across restarts: two fork-execs of the golden-master binary must agree.
add_test(NAME test_cross_restart
         COMMAND ${CMAKE_COMMAND} -DBIN=$<TARGET_FILE:test_golden_master>
                 -P ${CMAKE_CURRENT_SOURCE_DIR}/cross_restart.cmake)

# Differential validity vs OMPL (spec 5.4). Opt-in: needs an OMPL install.
if(DETPLAN_DIFFERENTIAL)
    find_package(ompl REQUIRED)
    add_executable(test_ompl_differential test_ompl_differential.cpp)
    if(TARGET ompl::ompl)
        target_link_libraries(test_ompl_differential PRIVATE detplan GTest::gtest_main ompl::ompl)
    else()
        target_include_directories(test_ompl_differential PRIVATE ${OMPL_INCLUDE_DIRS})
        target_link_libraries(test_ompl_differential PRIVATE detplan GTest::gtest_main ${OMPL_LIBRARIES})
    endif()
    add_test(NAME test_ompl_differential COMMAND test_ompl_differential)
endif()
