d2k_add_program(dtest SOURCES dtest.cxx DEPENDS dyno dynoAux dynoNoDisp)
d2k_add_program(mtest SOURCES mtest.cxx DEPENDS dyno dynoAux dynoNoDisp)

if(BUILD_TESTING)
  add_test(NAME dyno.sparse_matrix COMMAND dtest)
  foreach(case IN ITEMS test test0 test1 test2 test4)
    add_test(NAME dyno.${case} COMMAND mtest ${case}.hjson
      WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
  endforeach()
endif()
