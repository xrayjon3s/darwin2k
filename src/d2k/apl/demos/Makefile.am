d2kmodule_LTLIBRARIES = \
 libsynEvalDEMO.la

noinst_HEADERS = demoLocal.h demoEval.h 

libsynEvalDEMO_la_SOURCES  = \
 demoEval.cxx

libsynEvalDEMO_la_LDFLAGS  = -export-dynamic -rpath=$(d2kmoduledir)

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
