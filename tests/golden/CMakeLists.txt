# Regression tests: rerun the simulator demos and the dyno test cases, and
# compare the results with those recorded in expected/. To accept new results,
# run ctest -R golden with D2K_UPDATE_GOLDEN=1 in the environment.
add_executable(compare_numbers compare_numbers.cxx)
add_executable(golden_sim golden_sim.cxx)
target_link_libraries(golden_sim PRIVATE synNoDisp d2k_all)
set_target_properties(golden_sim PROPERTIES ENABLE_EXPORTS ON)

# d2k_add_golden_test(<name> TOLERANCE <number> DIRECTORY <directory>
#                     COMMAND <argument>...)
# "@OUTPUT@" in the command stands for the file to write.
function(d2k_add_golden_test name)
  cmake_parse_arguments(PARSE_ARGV 1 ARG "" "TOLERANCE;DIRECTORY" "COMMAND")
  set(output ${CMAKE_CURRENT_BINARY_DIR}/${name}.txt)
  string(REPLACE "@OUTPUT@" "${output}" command "${ARG_COMMAND}")
  add_test(NAME golden.${name}
    COMMAND ${CMAKE_COMMAND}
      -DEXPECTED=${CMAKE_CURRENT_SOURCE_DIR}/expected/${name}.txt
      -DACTUAL=${output} -DTOLERANCE=${ARG_TOLERANCE}
      -DCOMPARE=$<TARGET_FILE:compare_numbers>
      -P ${CMAKE_CURRENT_SOURCE_DIR}/run_golden.cmake -- ${command}
    WORKING_DIRECTORY ${ARG_DIRECTORY})
  set_tests_properties(golden.${name} PROPERTIES
    ENVIRONMENT "D2K_MODULE_DIR=${PROJECT_BINARY_DIR}/plugins")
endfunction()

set(demo_dir ${PROJECT_BINARY_DIR}/src/d2k/test/demo)
function(d2k_add_golden_demo name tolerance params)
  d2k_add_golden_test(demo-${name} TOLERANCE ${tolerance}
    DIRECTORY ${demo_dir}
    COMMAND $<TARGET_FILE:golden_sim> headless-${params} @OUTPUT@ ${ARGN})
endfunction()
d2k_add_golden_demo(dual 1e-6 rocker-dual.p rocker.l rockerBogie2.l)
d2k_add_golden_demo(hex 1e-6 terrain.p hex4.l)
d2k_add_golden_demo(moonPatrol 1e-6 moonPatrol.p moonPatrol.l)
d2k_add_golden_demo(moonPatrol8 1e-6 moonPatrol.p moonPatrol8.l)
d2k_add_golden_demo(ramp 1e-6 ramp.p ramp-Rover.l)
d2k_add_golden_demo(rockerBogie 1e-6 rocker.p rockerBogie2.l)
d2k_add_golden_demo(rover 1e-6 rover.p rocker2.l)

# The motion of rovers on terrain is chaotic: differences in rounding, which any
# change of the math or the compiler flags can cause, grow above the tolerance
# after about a second. The states before then show whether results are the same
# otherwise. If only the cases above fail, update them.
function(d2k_add_golden_demo_start name time params)
  d2k_add_golden_test(demo-${name}-start TOLERANCE 1e-6
    DIRECTORY ${demo_dir}
    COMMAND $<TARGET_FILE:golden_sim> -t ${time} headless-${params} @OUTPUT@
      ${ARGN})
endfunction()
d2k_add_golden_demo_start(dual 0.15 rocker-dual.p rocker.l rockerBogie2.l)
d2k_add_golden_demo_start(hex 0.8 terrain.p hex4.l)
d2k_add_golden_demo_start(moonPatrol 0.8 moonPatrol.p moonPatrol.l)
d2k_add_golden_demo_start(moonPatrol8 0.8 moonPatrol.p moonPatrol8.l)
d2k_add_golden_demo_start(ramp 0.4 ramp.p ramp-Rover.l)
d2k_add_golden_demo_start(rockerBogie 0.2 rocker.p rockerBogie2.l)
d2k_add_golden_demo_start(rover 0.8 rover.p rocker2.l)

# The cases are parameter files for mtest.
file(GLOB cases CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/mtest/*.p)
foreach(case IN LISTS cases)
  get_filename_component(name ${case} NAME_WE)
  d2k_add_golden_test(mtest-${name} TOLERANCE 1e-6
    DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/mtest
    COMMAND $<TARGET_FILE:mtest> ${case} @OUTPUT@)
endforeach()

d2k_add_golden_test(genetic TOLERANCE 1e-6
  DIRECTORY ${demo_dir}
  COMMAND $<TARGET_FILE:golden_pm> @OUTPUT@
    hex4.l rocker2.l rockerBogie2.l moonPatrol.l manip.l)
