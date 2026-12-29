if(D2K_WITH_XFORMS)
  d2k_add_program(displayCfgGL
    SOURCES displayCfgGL.cxx guiControl.cxx cfgGUI.cxx
    DEPENDS synGLDispWhole d2k_all)
  d2k_add_program(ctestGL
    SOURCES ctest.cxx
    DEPENDS synGLDispWhole d2k_all)
endif()

if(NOT BUILD_TESTING)
  return()
endif()

# Smoke tests: run the simulator demos without a display. They use copies of
# the demo files in which the OpenGL display is swapped for its base class,
# which does nothing.
set(demo_dir ${CMAKE_CURRENT_BINARY_DIR}/demo)
file(COPY demo/ DESTINATION ${demo_dir})

# d2k_add_demo_test(<name> <parameter file> <configuration file>...)
function(d2k_add_demo_test name params)
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/demo/${params})
  file(READ demo/${params} text)
  string(REPLACE "glDisplayHook" "d2kDisplayHook" text "${text}")
  # The parser does not accept an empty section, so keep a dummy entry.
  string(REPLACE "char auxFunc0[80] = \"glDisplayInit\"" "int unused = 0"
    text "${text}")
  file(WRITE ${demo_dir}/headless-${params} "${text}")
  add_test(NAME demo.${name} COMMAND d2kSim headless-${params} ${ARGN}
    WORKING_DIRECTORY ${demo_dir})
  set_tests_properties(demo.${name} PROPERTIES
    ENVIRONMENT "D2K_MODULE_DIR=${PROJECT_BINARY_DIR}/plugins"
    FAIL_REGULAR_EXPRESSION "ERROR:")
endfunction()

d2k_add_demo_test(dual rocker-dual.p rocker.l rockerBogie2.l)
d2k_add_demo_test(hex terrain.p hex4.l)
d2k_add_demo_test(moonPatrol moonPatrol.p moonPatrol.l)
d2k_add_demo_test(moonPatrol8 moonPatrol.p moonPatrol8.l)
d2k_add_demo_test(ramp ramp.p ramp-Rover.l)
d2k_add_demo_test(rockerBogie rocker.p rockerBogie2.l)
d2k_add_demo_test(rover rover.p rocker2.l)
