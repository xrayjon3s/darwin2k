d2klib_LIBRARIES = libmechanism.a
libmechanism_a_SOURCES = \
 mechanism.cxx \
 part.cxx \
 connections.cxx \
 assembly.cxx \
 joint.cxx \
 mpoly.cxx \
 mlink.cxx

d2kinclude_HEADERS = mechanism.h
noinst_HEADERS = mechLocal.h

INCLUDES = -I$(top_srcdir)/src/ddcore/misc/ \
 -I$(top_srcdir)/src/ddcore/matrix \
 -I$(top_srcdir)/src/d2k/misc/ \
 -I$(top_srcdir)/src/d2k/db \
 -I$(top_srcdir)/src/d2k/cfg/ \
 -I$(top_srcdir)/src/d2k/collision

EXTRA_DIST = dynamicSystem.cxx link.cxx svals.cxx svals.h svOps.h
