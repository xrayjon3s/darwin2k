d2kmodule_LTLIBRARIES = \
 libsynffPM.la \
 libsynffEval.la

noinst_HEADERS = ffLocal.h ffEval.h ffModules.h

libsynffPM_la_SOURCES    = ffModules.cxx

libsynffEval_la_SOURCES  = \
 ffModules.cxx \
 ffEval.cxx

libsynffPM_la_LDFLAGS    = -export-dynamic -rpath=$(d2kmoduledir)
libsynffEval_la_LDFLAGS  = -export-dynamic -rpath=$(d2kmoduledir)

INCLUDES = -I$(top_srcdir)/src/ddcore/misc \
 -I$(top_srcdir)/src/ddcore/matrix \
 -I$(top_srcdir)/src/dyno/mechanism \
 -I$(top_srcdir)/src/dyno/dynoAux \
 -I$(top_srcdir)/src/d2k/misc \
 -I$(top_srcdir)/src/d2k/d2kcore \
 -I$(top_srcdir)/src/d2k/modules \
 -I$(top_srcdir)/src/d2k/collision \
 -I$(top_srcdir)/src/d2k/ctrl \
 -I$(top_srcdir)/src/d2k/metrics \
 -I$(top_srcdir)/src/d2k/apl/path 

EXTRA_DIST = displayCfg.cxx ffDisp.cxx
