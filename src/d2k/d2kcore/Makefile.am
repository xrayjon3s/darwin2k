d2klib_LIBRARIES = libd2k.a 
libd2k_a_SOURCES = \
  baseModule.cxx \
  components.cxx \
  componentDB.cxx \
  configuration.cxx \
  d2kComponent.cxx \
  d2kSimulator.cxx \
  d2kDisplayHook.cxx \
  dynamicLibs.cxx \
  evaluator.cxx \
  globals.cxx \
  linkForce.cxx \
  metric.cxx \
  module.cxx \
  parseCfg.cxx \
  payload.cxx \
  serialChain.cxx \
  synDB.cxx \
  tools.cxx \
  comp_grammar.yxx \
  comp_lexer.lxx 

d2kinclude_HEADERS = \
  cfgComponent.h \
  cfgInline.h \
  components.h \
  componentDB.h \
  configuration.h \
  d2kComponent.h \
  d2kSimulator.h \
  d2kDisplayHook.h \
  simUpdateHook.h \
  dynamicLibs.h \
  evaluator.h \
  globals.h \
  linkForce.h \
  metric.h \
  parseCfg.h \
  payload.h \
  pmComponent.h \
  synDB.h \
  darwin2k.h

AM_LFLAGS= -PcompDB
LEX_OUTPUT_ROOT = lex.compDB
AM_YFLAGS= -d -pcompDB

INCLUDES = -I$(top_srcdir)/src/ddcore/misc/ \
 -I$(top_srcdir)/src/ddcore/matrix \
 -I$(top_srcdir)/src/dyno/mechanism/ \
 -I$(top_srcdir)/src/dyno/dynoAux/ 

EXTRA_DIST = d2kLocal.h comp_grammar.h

