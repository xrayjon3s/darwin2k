bison_target(CompGrammar comp_grammar.yxx
  ${CMAKE_CURRENT_BINARY_DIR}/comp_grammar.cxx
  COMPILE_FLAGS "-pcompDB"
  DEFINES_FILE ${CMAKE_CURRENT_BINARY_DIR}/comp_grammar.h)
flex_target(CompLexer comp_lexer.lxx
  ${CMAKE_CURRENT_BINARY_DIR}/comp_lexer.cxx
  COMPILE_FLAGS "-PcompDB")
add_flex_bison_dependency(CompLexer CompGrammar)

d2k_add_library(d2k
  SOURCES
    baseModule.cxx
    componentDB.cxx
    components.cxx
    configuration.cxx
    d2kComponent.cxx
    d2kDisplayHook.cxx
    d2kSimulator.cxx
    dynamicLibs.cxx
    evaluator.cxx
    globals.cxx
    linkForce.cxx
    metric.cxx
    module.cxx
    parseCfg.cxx
    payload.cxx
    serialChain.cxx
    synDB.cxx
    tools.cxx
    ${BISON_CompGrammar_OUTPUTS}
    ${FLEX_CompLexer_OUTPUTS}
  HEADERS
    cfgComponent.h
    cfgInline.h
    componentDB.h
    components.h
    configuration.h
    d2kComponent.h
    d2kDisplayHook.h
    d2kSimulator.h
    darwin2k.h
    dynamicLibs.h
    evaluator.h
    globals.h
    linkForce.h
    metric.h
    parseCfg.h
    payload.h
    pmComponent.h
    simUpdateHook.h
    synDB.h
  DEPENDS
    dyno
    dynoAux
    ${CMAKE_DL_LIBS})
target_include_directories(d2k PRIVATE ${CMAKE_CURRENT_BINARY_DIR})
