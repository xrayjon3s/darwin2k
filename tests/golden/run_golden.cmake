# Runs the command after "--", then compares the file it writes (ACTUAL) with
# EXPECTED. With D2K_UPDATE_GOLDEN set, replaces EXPECTED instead.
set(command "")
set(in_command FALSE)
math(EXPR last "${CMAKE_ARGC} - 1")
foreach(i RANGE ${last})
  if(in_command)
    list(APPEND command "${CMAKE_ARGV${i}}")
  elseif("${CMAKE_ARGV${i}}" STREQUAL "--")
    set(in_command TRUE)
  endif()
endforeach()

file(REMOVE ${ACTUAL})
execute_process(COMMAND ${command} RESULT_VARIABLE result
  OUTPUT_VARIABLE output ERROR_VARIABLE output)
if(NOT result EQUAL 0 OR NOT EXISTS ${ACTUAL})
  message(FATAL_ERROR "command failed (${result}): ${command}\n${output}")
endif()
if(DEFINED ENV{D2K_UPDATE_GOLDEN})
  configure_file(${ACTUAL} ${EXPECTED} COPYONLY)
  return()
endif()
execute_process(COMMAND ${COMPARE} ${EXPECTED} ${ACTUAL} ${TOLERANCE}
  RESULT_VARIABLE result)
if(NOT result EQUAL 0)
  message(FATAL_ERROR "${ACTUAL} differs from ${EXPECTED}")
endif()
