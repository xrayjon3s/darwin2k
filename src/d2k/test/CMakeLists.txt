if(NOT BUILD_TESTING)
  return()
endif()

# Smoke tests: run the simulator demos without a display. They use copies of
# the demo files in which the OpenGL display is swapped for its base class,
# which does nothing.
set(demo_dir ${CMAKE_CURRENT_BINARY_DIR}/demo)
file(COPY demo/ DESTINATION ${demo_dir})

# Writes the copy of a parameter file in the demo directory, and sets
# 'headless' to its name.
function(d2k_make_headless params)
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/demo/${params})
  file(READ demo/${params} text)
  string(REPLACE "glDisplayHook" "d2kDisplayHook" text "${text}")
  string(REPLACE "auxFuncs: [\"glDisplayInit\"]" "" text "${text}")
  string(REGEX REPLACE "([^/]+)$" "headless-\\1" headless ${params})
  file(WRITE ${demo_dir}/${headless} "${text}")
  set(headless ${headless} PARENT_SCOPE)
endfunction()

# d2k_add_demo_test(<name> <program> <argument>...)
function(d2k_add_demo_test name)
  add_test(NAME demo.${name} COMMAND ${ARGN} WORKING_DIRECTORY ${demo_dir})
  set_tests_properties(demo.${name} PROPERTIES
    ENVIRONMENT "D2K_MODULE_DIR=${PROJECT_BINARY_DIR}/plugins"
    FAIL_REGULAR_EXPRESSION "ERROR:")
endfunction()

# d2k_add_sim_test(<name> <parameter file> <configuration file>...)
function(d2k_add_sim_test name params)
  d2k_make_headless(${params})
  d2k_add_demo_test(${name} d2kSim ${headless} ${ARGN})
endfunction()

# d2k_add_eval_test(<name> <optimizer's file> <parameter file> <configuration>)
function(d2k_add_eval_test name metrics params configuration)
  d2k_make_headless(${params})
  d2k_add_demo_test(${name}
    evStandalone ${metrics} ${headless} ${configuration})
endfunction()

d2k_add_sim_test(dual rocker-dual.hjson rocker.cfg.hjson rockerBogie2.cfg.hjson)
d2k_add_sim_test(hex terrain.hjson hex4.cfg.hjson)
d2k_add_sim_test(moonPatrol moonPatrol.hjson moonPatrol.cfg.hjson)
d2k_add_sim_test(moonPatrol8 moonPatrol.hjson moonPatrol8.cfg.hjson)
d2k_add_sim_test(ramp ramp.hjson ramp-Rover.cfg.hjson)
d2k_add_sim_test(rockerBogie rocker.hjson rockerBogie2.cfg.hjson)
d2k_add_sim_test(tether ttest.hjson tether.cfg.hjson)
d2k_add_sim_test(rover rover.hjson rocker2.cfg.hjson)

d2k_add_eval_test(antenna
  p/ap/apPM.hjson p/ap/apEval.hjson p/ap/rover.cfg.hjson)
set_tests_properties(demo.antenna PROPERTIES
  PASS_REGULAR_EXPRESSION "pathCompletionMetric: val = 1.000000")
d2k_add_eval_test(arm p/ss/pm.hjson p/ss/ssEval.hjson p/ss/manip.cfg.hjson)
d2k_add_eval_test(freeFlyer p/ff/ffPM.hjson p/ff/ff.hjson p/ff/best8.cfg.hjson)
d2k_add_eval_test(handler
  p/mh/mhPM.hjson p/mh/mhEval.hjson p/mh/handler.cfg.hjson)
# the time is 100 s if the base can't drive from one path to the next one
set_tests_properties(demo.handler PROPERTIES PASS_REGULAR_EXPRESSION
  "pathCompletionMetric: val = 1.000000.*timeMetric: val = [1-9][0-9]\\.")
d2k_add_eval_test(sky p/sky/skyPM.hjson p/sky/skyEval.hjson p/sky/sky.cfg.hjson)
set_tests_properties(demo.sky PROPERTIES
  PASS_REGULAR_EXPRESSION "taskCompletionMetric: val = 1.000000")
d2k_add_eval_test(stacker
  p/stacker/stackerPM.hjson p/stacker/stackerEval.hjson
  p/stacker/gantry.cfg.hjson)
set_tests_properties(demo.stacker PROPERTIES
  PASS_REGULAR_EXPRESSION "pathCompletionMetric: val = 1.000000")
d2k_add_eval_test(walker p/walker/walkerPM.hjson walker.hjson walker2.cfg.hjson)
set_tests_properties(demo.walker PROPERTIES
  PASS_REGULAR_EXPRESSION "taskCompletionMetric: val = 1.000000")
