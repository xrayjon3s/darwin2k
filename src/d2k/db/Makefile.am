d2klib_LIBRARIES = libsyndb.a
d2kmodule_LTLIBRARIES = \
 libsynPMStub.la \
 libsynEvalStub.la \
 libsynEvalStubD.la

libsyndb_a_SOURCES = \
 synDB.cxx \
 builtInSynTypes.cxx \
 comp_grammar.yxx \
 comp_lexer.lxx \
 componentDB.cxx \
 parseCfg.cxx \
 d2kComponent.cxx

AM_LFLAGS= -PcompDB
LEX_OUTPUT_ROOT = lex.compDB
AM_YFLAGS= -d -pcompDB

libsynPMStub_la_SOURCES    = synTypesStub.cxx
libsynEvalStub_la_SOURCES  = synTypesStub.cxx
libsynEvalStubD_la_SOURCES = synTypesStub.cxx

libsynPMStub_la_LDFLAGS    = -export-dynamic -rpath=$(d2kmoduledir)
libsynEvalStub_la_LDFLAGS  = -export-dynamic -rpath=$(d2kmoduledir)
libsynEvalStubD_la_LDFLAGS = -export-dynamic -rpath=$(d2kmoduledir)

d2kinclude_HEADERS = componentDB.h \
 d2kComponent.h \
 parseCfg.h \
 pmComponent.h \
 synDB.h \
 cfgComponent.h

INCLUDES= -I$(top_srcdir)/src/ddcore/misc/ \
 -I$(top_srcdir)/src/ddcore/matrix/ \
 -I$(top_srcdir)/src/d2k/misc/ \
 -I$(top_srcdir)/src/dyno/mechanism \
 -I$(top_srcdir)/src/d2k/modules \
 -I$(top_srcdir)/src/d2k/metrics \
 -I$(top_srcdir)/src/d2k/cfg/

EXTRA_DIST = compTest.cxx synTypesStub.cxx comp_grammar.h
#DISTCLEANFILES = comp_grammar.h comp_grammar.cxx comp_lexer.cxx
