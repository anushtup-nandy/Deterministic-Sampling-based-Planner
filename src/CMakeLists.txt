add_library(detplan STATIC
    # PRNG — portable, no <random> distributions.
    prng/portable_mt19937.cpp
    prng/uniform_real.cpp

    # Sampling.
    sampling/halton.cpp
    sampling/sobol.cpp

    # Nearest-neighbour.
    nn/kd_tree.cpp

    # State spaces.
    spaces/real_vector_space.cpp
    spaces/se2_space.cpp
    spaces/reeds_shepp_space.cpp

    # Planners.
    planners/rrt_connect.cpp
    planners/dprm_star.cpp
    planners/shortcut.cpp

    # Collision — native World (boxes + spheres).
    collision/world.cpp

    # Diagnostics — callback call traces.
    trace/call_trace.cpp

    # Timing — rest-to-rest trajectories along a path.
    trajectory/trajectory.cpp

    # Hashing — quantisation + digests.
    hash/quantise.cpp
    hash/digest.cpp
)

# SemVer macros generated from project(VERSION ...).
configure_file(${PROJECT_SOURCE_DIR}/include/detplan/version.hpp.in
               ${PROJECT_BINARY_DIR}/include/detplan/version.hpp @ONLY)

# Public headers: consumers #include <detplan/...>. Private include of src/
target_include_directories(detplan
    PUBLIC
        $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
        $<BUILD_INTERFACE:${PROJECT_BINARY_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}
)

detplan_apply_flags(detplan)

# PIC so the static lib can link into shared objects
set_target_properties(detplan PROPERTIES POSITION_INDEPENDENT_CODE ON)

# Install / export rules.
include(GNUInstallDirs)
install(TARGETS detplan
    EXPORT detplanTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
)
install(DIRECTORY ${PROJECT_SOURCE_DIR}/include/detplan
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
    PATTERN "*.in" EXCLUDE
)
install(FILES ${PROJECT_BINARY_DIR}/include/detplan/version.hpp
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/detplan
)
install(EXPORT detplanTargets
    FILE      detplanConfig.cmake
    NAMESPACE detplan::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/detplan
)
