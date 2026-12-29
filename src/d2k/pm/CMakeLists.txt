# The population manager's display is part of the program, so for now all of
# these need XForms.
if(NOT D2K_WITH_XFORMS)
  return()
endif()

bison_target(DfGrammar df_grammar.yxx
  ${CMAKE_CURRENT_BINARY_DIR}/df_grammar.cxx
  COMPILE_FLAGS "-pdf"
  DEFINES_FILE ${CMAKE_CURRENT_BINARY_DIR}/df_grammar.h)
flex_target(DfLexer df_lexer.lxx
  ${CMAKE_CURRENT_BINARY_DIR}/df_lexer.cxx
  COMPILE_FLAGS "-Pdf")
add_flex_bison_dependency(DfLexer DfGrammar)

set(pm_core
  cfgFilter.cxx
  df.cxx
  genOps.cxx
  pdb.cxx
  pmViewer.cxx
  pmdisplay.cxx
  pminit.cxx
  pmmain.cxx
  pmutil.cxx
  req.cxx
  ${BISON_DfGrammar_OUTPUTS}
  ${FLEX_DfLexer_OUTPUTS})

function(d2k_add_pm_program name)
  d2k_add_program(${name}
    SOURCES ${ARGN}
    DEPENDS d2k_all XForms::XForms)
  target_include_directories(${name} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_BINARY_DIR}
    ../eval
    ../disp)
endfunction()

d2k_add_pm_program(pmStandalone ${pm_core} pmeval.cxx)
if(D2K_WITH_RTC)
  d2k_add_pm_program(pm ${pm_core} pmcomm.cxx)
  d2k_add_pm_program(pmCmd pmCmd.cxx)
  d2k_add_pm_program(handOfGod handOfGod.cxx)
  foreach(program IN ITEMS pm pmCmd handOfGod)
    target_link_libraries(${program} PRIVATE RTC::RTC)
  endforeach()
endif()

install(FILES cfgFilter.h df.h genOps.h messages.h pdb.h pm.h pmViewer.h req.h
  DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/darwin2k)
