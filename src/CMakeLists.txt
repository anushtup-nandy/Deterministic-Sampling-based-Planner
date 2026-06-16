add_library(detplan STATIC
    # PRNG — portable, no <random> distributions.
    prng/portable_mt19937.cpp
    prng/uniform_real.cpp

    # Sampling.
    # sampling/halton.cpp        # TODO
    # sampling/sobol.cpp         # TODO

    # Nearest-neighbour.
    nn/kd_tree.cpp

    # State spaces.
    spaces/real_vector_space.cpp
    # spaces/se2_space.cpp       # TODO

    # Planners.
    planners/rrt_connect.cpp
    # planners/dprm_star.cpp     # TODO

    # Hashing — quantisation + digests.
    hash/quantise.cpp
    hash/digest.cpp
)

# Public headers: consumers #include <detplan/...>. Private include of src/
target_include_directories(detplan
    PUBLIC
        $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}
)

detplan_apply_flags(detplan)

# Install / export rules.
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
    FILE      detplanConfig.cmake
    NAMESPACE detplan::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/detplan
)
