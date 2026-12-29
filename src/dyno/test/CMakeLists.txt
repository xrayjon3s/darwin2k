d2k_add_program(dtest SOURCES dtest.cxx DEPENDS dyno dynoAux dynoNoDisp)
d2k_add_program(mtest SOURCES mtest.cxx DEPENDS dyno dynoAux dynoNoDisp)
if(D2K_WITH_XFORMS)
  d2k_add_program(mtestGL SOURCES mtest2.cxx DEPENDS dyno dynoAux dynoGLDisp)
endif()

if(BUILD_TESTING)
  add_test(NAME dyno.sparse_matrix COMMAND dtest)
  foreach(case IN ITEMS test test0 test1 test2 test4)
    add_test(NAME dyno.${case} COMMAND mtest ${case}.p
      WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
  endforeach()
endif()
