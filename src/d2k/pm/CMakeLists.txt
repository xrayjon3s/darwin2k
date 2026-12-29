# The parts of the population manager that do not depend on its display.
bison_target(DfGrammar df_grammar.yxx
  ${CMAKE_CURRENT_BINARY_DIR}/df_grammar.cxx
  COMPILE_FLAGS "-pdf"
  DEFINES_FILE ${CMAKE_CURRENT_BINARY_DIR}/df_grammar.h)
flex_target(DfLexer df_lexer.lxx
  ${CMAKE_CURRENT_BINARY_DIR}/df_lexer.cxx
  COMPILE_FLAGS "-Pdf")
add_flex_bison_dependency(DfLexer DfGrammar)

add_library(pmcore STATIC
  cfgFilter.cxx
  df.cxx
  genOps.cxx
  pdb.cxx
  req.cxx
  ${BISON_DfGrammar_OUTPUTS}
  ${FLEX_DfLexer_OUTPUTS})
target_link_libraries(pmcore PUBLIC d2k_all)
target_include_directories(pmcore PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
  ${CMAKE_CURRENT_BINARY_DIR})

install(FILES cfgFilter.h df.h genOps.h messages.h pdb.h pm.h pmViewer.h req.h
  DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/darwin2k)

# The display is part of the program, so for now the programs need XForms.
if(NOT D2K_WITH_XFORMS)
  return()
endif()

set(pm_sources
  pmViewer.cxx
  pmdisplay.cxx
  pminit.cxx
  pmmain.cxx
  pmutil.cxx)

function(d2k_add_pm_program name)
  d2k_add_program(${name}
    SOURCES ${ARGN}
    DEPENDS pmcore XForms::XForms)
  target_include_directories(${name} PRIVATE
    ../eval
    ../disp)
endfunction()

d2k_add_pm_program(pmStandalone ${pm_sources} pmeval.cxx)
if(D2K_WITH_RTC)
  d2k_add_pm_program(pm ${pm_sources} pmcomm.cxx)
  d2k_add_pm_program(pmCmd pmCmd.cxx)
  d2k_add_pm_program(handOfGod handOfGod.cxx)
  foreach(program IN ITEMS pm pmCmd handOfGod)
    target_link_libraries(${program} PRIVATE RTC::RTC)
  endforeach()
endif()
