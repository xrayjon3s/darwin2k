d2kmodule_LTLIBRARIES = \
 libsyndemoEval.la

noinst_HEADERS = demoLocal.h demoEval.h 

libsyndemoEval_la_SOURCES  = \
 demoEval.cxx

libsyndemoEval_la_LDFLAGS  = -export-dynamic -rpath=$(d2kmoduledir)

INCLUDES = -I$(top_srcdir)/src/ddcore/misc \
 -I$(top_srcdir)/src/ddcore/matrix \
 -I$(top_srcdir)/src/dyno/mechanism \
 -I$(top_srcdir)/src/dyno/dynoAux \
 -I$(top_srcdir)/src/d2k/misc \
 -I$(top_srcdir)/src/d2k/d2kcore \
 -I$(top_srcdir)/src/d2k/modules \
 -I$(top_srcdir)/src/d2k/collision \
 -I$(top_srcdir)/src/d2k/ctrl 



