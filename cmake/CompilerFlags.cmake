# Determinism-critical compiler flags.
#
# detplan_apply_flags(<target>) applies these PRIVATE to the given target only,
# so they are never inherited transitively by consumers. The FP flags are the
# point: -ffp-contract=off stops FMA fusion that would change results across
# targets, and -fno-fast-math forbids reassociation that breaks T1.

function(detplan_apply_flags target)
    if(MSVC)
        target_compile_options(${target} PRIVATE
            /W4 /WX
            /fp:precise
        )
    else()
        # GCC / Clang.
        target_compile_options(${target} PRIVATE
            -Wall -Wextra -Wpedantic -Werror
            -ffp-contract=off
            -fno-fast-math
        )
    endif()
endfunction()
