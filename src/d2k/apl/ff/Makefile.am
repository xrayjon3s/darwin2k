d2kmodule_LTLIBRARIES = \
 libsynPMFF.la \
 libsynEvalFF.la

noinst_HEADERS = ffLocal.h ffEval.h ffModules.h

libsynPMFF_la_SOURCES    = ffModules.cxx

libsynEvalFF_la_SOURCES  = \
 ffModules.cxx \
 ffEval.cxx

libsynPMFF_la_LDFLAGS    = -export-dynamic -rpath=$(d2kmoduledir)
libsynEvalFF_la_LDFLAGS  = -export-dynamic -rpath=$(d2kmoduledir)

INCLUDES = -I$(top_srcdir)/src/ddcore/misc \
 -I$(top_srcdir)/src/ddcore/matrix \
 -I$(top_srcdir)/src/d2k/misc \
 -I$(top_srcdir)/src/d2k/db \
 -I$(top_srcdir)/src/d2k/cfg \
 -I$(top_srcdir)/src/d2k/modules \
 -I$(top_srcdir)/src/dyno/mechanism \
 -I$(top_srcdir)/src/dyno/dynoAux \
 -I$(top_srcdir)/src/d2k/collision \
 -I$(top_srcdir)/src/d2k/ctrl \
 -I$(top_srcdir)/src/d2k/metrics \
 -I$(top_srcdir)/src/d2k/pm \
 -I$(top_srcdir)/src/d2k/eval

EXTRA_DIST = displayCfg.cxx ffDisp.cxx
