# Regression tests: rerun the simulator demos and the dyno test cases, and
# compare the results with those recorded in expected/. To accept new results,
# run ctest -R golden with D2K_UPDATE_GOLDEN=1 in the environment.
add_executable(compare_numbers compare_numbers.cxx)
add_executable(golden_sim golden_sim.cxx)
target_link_libraries(golden_sim PRIVATE synNoDisp d2k_all)
add_executable(check_motion check_motion.cxx)
target_link_libraries(check_motion PRIVATE synNoDisp d2k_all)
set_target_properties(golden_sim check_motion PROPERTIES ENABLE_EXPORTS ON)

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
# Simulates the demo for 'time' seconds.
#
# The motion of rovers on terrain is chaotic: differences in rounding, which any
# change of the math or of the processor's vector size can cause, grow above
# any useful tolerance after a while. These cases end before that. Without
# contact with the ground, the results are comparable for much longer.
function(d2k_add_golden_demo name time params)
  d2k_add_golden_test(demo-${name} TOLERANCE 1e-6
    DIRECTORY ${demo_dir}
    COMMAND $<TARGET_FILE:golden_sim> headless-${params} @OUTPUT@ ${time}
      ${ARGN})
endfunction()
d2k_add_golden_demo(dual 0.5 rocker-dual.hjson rocker.cfg.hjson rockerBogie2.cfg.hjson)
d2k_add_golden_demo(hex 1 terrain.hjson hex4.cfg.hjson)
d2k_add_golden_demo(moonPatrol 8 moonPatrol.hjson moonPatrol.cfg.hjson)
d2k_add_golden_demo(moonPatrol8 8 moonPatrol.hjson moonPatrol8.cfg.hjson)
d2k_add_golden_demo(ramp 0.4 ramp.hjson ramp-Rover.cfg.hjson)
d2k_add_golden_demo(rockerBogie 0.3 rocker.hjson rockerBogie2.cfg.hjson)
d2k_add_golden_demo(rover 0.8 rover.hjson rocker2.cfg.hjson)
# a tether on a reel, and one with a constant length. The arm of the first
# one swings freely, which amplifies differences in rounding: keep it short.
d2k_add_golden_demo(tether 0.6 ttest.hjson tether.cfg.hjson)
d2k_add_golden_demo(tether-fixed 1.5 ttest.hjson moonPatrol.cfg.hjson)

# Later than that, only check that the robots move plausibly. The limits leave
# room for differences between processors. Most of the demos end with robots
# that drive off the terrain; the times are before that.
function(d2k_add_motion_test name time params)
  cmake_parse_arguments(PARSE_ARGV 3 ARG "" "" "LIMITS;CFGS")
  add_test(NAME motion.${name}
    COMMAND check_motion headless-${params} ${time} ${ARG_LIMITS} --
      ${ARG_CFGS}
    WORKING_DIRECTORY ${demo_dir})
  set_tests_properties(motion.${name} PROPERTIES
    ENVIRONMENT "D2K_MODULE_DIR=${PROJECT_BINARY_DIR}/plugins")
endfunction()
d2k_add_motion_test(dual 2 rocker-dual.hjson
  LIMITS minDistance=1.2 maxDistance=3 maxTilt=25 maxClimb=0.2 maxFall=0.8
    maxStretch=0.1 maxSpeed=4
  CFGS rocker.cfg.hjson rockerBogie2.cfg.hjson)
d2k_add_motion_test(hex 20 terrain.hjson
  LIMITS maxDistance=0.3 maxTilt=10 maxClimb=0.1 maxFall=1.3 maxStretch=0.15
    maxSpeed=4
  CFGS hex4.cfg.hjson)
d2k_add_motion_test(moonPatrol 9 moonPatrol.hjson
  LIMITS minDistance=7 maxDistance=11 maxTilt=30 maxClimb=0.2 maxFall=2.5
    maxStretch=0.1 maxSpeed=5
  CFGS moonPatrol.cfg.hjson)
d2k_add_motion_test(moonPatrol8 9 moonPatrol.hjson
  LIMITS minDistance=7 maxDistance=12 maxTilt=30 maxClimb=0.2 maxFall=2.5
    maxStretch=0.1 maxSpeed=5
  CFGS moonPatrol8.cfg.hjson)
d2k_add_motion_test(ramp 2 ramp.hjson
  LIMITS minDistance=2.5 maxDistance=5 maxTilt=60 maxClimb=0.2 maxFall=4.5
    maxStretch=0.1 maxSpeed=8
  CFGS ramp-Rover.cfg.hjson)
d2k_add_motion_test(rockerBogie 5 rocker.hjson
  LIMITS minDistance=3 maxDistance=6 maxTilt=30 maxClimb=0.3 maxFall=0.5
    maxStretch=0.1 maxSpeed=3
  CFGS rockerBogie2.cfg.hjson)
d2k_add_motion_test(rover 20 rover.hjson
  LIMITS minDistance=2.5 maxDistance=6 maxTilt=35 maxClimb=1 maxFall=0.6
    maxStretch=0.15 maxSpeed=3
  CFGS rocker2.cfg.hjson)

# The cases are parameter files for mtest.
file(GLOB cases CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/mtest/*.hjson)
foreach(case IN LISTS cases)
  get_filename_component(name ${case} NAME_WE)
  d2k_add_golden_test(mtest-${name} TOLERANCE 1e-6
    DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/mtest
    COMMAND $<TARGET_FILE:mtest> ${case} @OUTPUT@)
endforeach()

d2k_add_golden_test(genetic TOLERANCE 1e-6
  DIRECTORY ${demo_dir}
  COMMAND $<TARGET_FILE:golden_pm> @OUTPUT@
    hex4.cfg.hjson rocker2.cfg.hjson rockerBogie2.cfg.hjson moonPatrol.cfg.hjson manip.cfg.hjson)
