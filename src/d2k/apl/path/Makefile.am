d2kmodule_LTLIBRARIES = \
 libsynpathEval.la

noinst_HEADERS = pathEvaluator.h 

libsynpathEval_la_SOURCES  = \
 pathEvaluator.cxx

libsynEvalPATH_la_LDFLAGS  = -export-dynamic -rpath=$(d2kmoduledir)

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
 -I$(top_srcdir)/src/d2k/pm \
 -I$(top_srcdir)/src/d2k/eval

