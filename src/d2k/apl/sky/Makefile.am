d2kmodule_LTLIBRARIES = \
 libsynPMSky.la \
 libsynEvalSky.la \
 libsynEvalSkyD.la \
 libSkyDisp.la

libsynPMSky_la_SOURCES   = skyModules.cxx

libsynEvalSky_la_SOURCES = \
 skyModules.cxx \
 skyComponents.cxx \
 skyEval.cxx

libSkyDisp_la_SOURCES = \
 skyModules.cxx \
 skyComponents.cxx

libsynEvalSkyD_la_SOURCES = \
 skyModules.cxx \
 skyComponents.cxx \
 skyEval.cxx

libsynPMSky_la_LDFLAGS    = -export-dynamic -rpath=$(d2kmoduledir)
libsynEvalSky_la_LDFLAGS  = -export-dynamic -rpath=$(d2kmoduledir)
libsynEvalSkyD_la_LDFLAGS = -export-dynamic -rpath=$(d2kmoduledir)
libSkyDisp_la_LDFLAGS     = -export-dynamic -rpath=$(d2kmoduledir)

INCLUDES = -I$(top_srcdir)/src/ddcore/misc/ \
  -I$(top_srcdir)/src/ddcore/matrix \
  -I$(top_srcdir)/src/d2k/misc/ \
  -I$(top_srcdir)/src/d2k/db \
  -I$(top_srcdir)/src/d2k/cfg \
  -I$(top_srcdir)/src/d2k/modules/ \
  -I$(top_srcdir)/src/d2k/mechanism/ \
  -I$(top_srcdir)/src/d2k/collision \
  -I$(top_srcdir)/src/d2k/ctrl \
  -I$(top_srcdir)/src/d2k/metrics \
  -I$(top_srcdir)/src/d2k/pm \
  -I$(top_srcdir)/src/d2k/eval

EXTRA_DIST = skyComponents.h skyEval.h skyModules.h \
 skyDisp.cxx skyEvalDisp.cxx skyEvalNoDisp.cxx
