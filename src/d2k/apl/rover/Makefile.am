d2kmodule_LTLIBRARIES = \
 libsynEvalRover.la \
 libsynEvalRoverD.la

d2kinclude_HEADERS = \
 roverEval.h

noinst_HEADERS = roverLocal.h

libsynEvalRover_la_SOURCES    = roverEval.cxx
libsynEvalRoverD_la_SOURCES   = roverEval.cxx

libsynEvalRover_la_LDFLAGS    = -export-dynamic -rpath=$(d2kmoduledir)
libsynEvalRoverD_la_LDFLAGS   = -export-dynamic -rpath=$(d2kmoduledir)

INCLUDES = -I$(top_srcdir)/src/ddcore/misc/ \
 -I$(top_srcdir)/src/ddcore/matrix \
 -I$(top_srcdir)/src/d2k/misc/ \
 -I$(top_srcdir)/src/d2k/db \
 -I$(top_srcdir)/src/d2k/cfg \
 -I$(top_srcdir)/src/d2k/modules/ \
 -I$(top_srcdir)/src/dyno/mechanism/ \
 -I$(top_srcdir)/src/dyno/dynoAux/ \
 -I$(top_srcdir)/src/d2k/collision \
 -I$(top_srcdir)/src/d2k/ctrl \
 -I$(top_srcdir)/src/d2k/metrics \
 -I$(top_srcdir)/src/d2k/terrain \
 -I$(top_srcdir)/src/d2k/disp \
 -I$(top_srcdir)/src/d2k/pm \
 -I$(top_srcdir)/src/d2k/eval

EXTRA_DIST = README
