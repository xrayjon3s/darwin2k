d2klib_LIBRARIES = libmodules.a
libmodules_a_SOURCES = \
 joints.cxx \
 componentJoints.cxx \
 bases.cxx \
 links.cxx \
 locomotion.cxx \
 tools.cxx \
 tether.cxx 


d2kinclude_HEADERS = bases.h tools.h links.h joints.h locomotion.h \
 componentJoints.h modules.h tether.h
noinst_HEADERS = modLocal.h

INCLUDES = -I$(top_srcdir)/src/ddcore/misc/ \
 -I$(top_srcdir)/src/ddcore/matrix/ \
 -I$(top_srcdir)/src/d2k/misc/ \
 -I$(top_srcdir)/src/d2k/d2kcore/ \
 -I$(top_srcdir)/src/dyno/mechanism/ \
 -I$(top_srcdir)/src/dyno/dynoAux/ \
 -I$(top_srcdir)/src/d2k/terrain

EXTRA_DIST = metricdata.cfm oldcode.cxx
