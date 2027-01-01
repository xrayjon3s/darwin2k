bison_target(DfGrammar df_grammar.yxx
  ${CMAKE_CURRENT_BINARY_DIR}/df_grammar.cxx
  COMPILE_FLAGS "-pdf"
  DEFINES_FILE ${CMAKE_CURRENT_BINARY_DIR}/df_grammar.h)
flex_target(DfLexer df_lexer.lxx
  ${CMAKE_CURRENT_BINARY_DIR}/df_lexer.cxx
  COMPILE_FLAGS "-Pdf")
add_flex_bison_dependency(DfLexer DfGrammar)

d2k_add_library(pmCore
  SOURCES
    cfgEvaluation.cxx
    cfgFilter.cxx
    df.cxx
    evaluationPool.cxx
    genOps.cxx
    messageLink.cxx
    pdb.cxx
    pmControls.cxx
    pmGui.cxx
    pminit.cxx
    pmmain.cxx
    pmutil.cxx
    req.cxx
    ${BISON_DfGrammar_OUTPUTS}
    ${FLEX_DfLexer_OUTPUTS}
  HEADERS
    cfgEvaluation.h
    cfgFilter.h
    df.h
    evaluationPool.h
    genOps.h
    messageLink.h
    messages.h
    pdb.h
    pm.h
    pmControls.h
    pmGui.h
    req.h
  DEPENDS d2k_all)
target_link_libraries(pmCore PUBLIC Threads::Threads)
target_include_directories(pmCore PRIVATE ${CMAKE_CURRENT_BINARY_DIR} ../eval)

d2k_add_program(pmStandalone
  SOURCES pmeval.cxx pmNoGui.cxx
  DEPENDS pmCore)
d2k_add_program(countTopo
  SOURCES countTopo.cxx
  DEPENDS synNoDisp d2k_all)
d2k_add_program(pm
  SOURCES pmcomm.cxx pmNoGui.cxx
  DEPENDS pmCore)
d2k_add_program(pmCmd SOURCES pmCmd.cxx DEPENDS pmCore)
d2k_add_program(handOfGod SOURCES handOfGod.cxx DEPENDS pmCore)
