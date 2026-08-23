# T1 across process restarts: run the golden-master binary twice as separate
# processes (fresh ASLR each time) and require identical GOLDEN digest lines.
function(run_once out)
  execute_process(COMMAND ${CMAKE_COMMAND} -E env GOLDEN_DUMP=1 ${BIN}
                  RESULT_VARIABLE rc OUTPUT_QUIET ERROR_VARIABLE err)
  if(NOT rc EQUAL 0)
    message(FATAL_ERROR "golden-master run failed (rc=${rc})")
  endif()
  string(REGEX MATCHALL "GOLDEN [^\n]*" digests "${err}")
  set(${out} "${digests}" PARENT_SCOPE)
endfunction()

run_once(first)
run_once(second)

if(first STREQUAL "")
  message(FATAL_ERROR "no GOLDEN lines captured; GOLDEN_DUMP plumbing broken")
endif()
if(NOT first STREQUAL second)
  message(FATAL_ERROR "T1 violated across restarts:\n${first}\n  vs\n${second}")
endif()
