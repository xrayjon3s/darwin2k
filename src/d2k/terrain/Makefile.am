# NOTE: support for building binaries is not included from Imakefile
d2klib_LIBRARIES = libterrain.a
libterrain_a_SOURCES = \
 terrain.cxx \
 hexController.cxx \
 patch.cxx \
 terrainGenerator.cxx

d2kinclude_HEADERS = \
 terrain.h \
 hexController.h
noinst_HEADERS = patch.h

INCLUDES = -I$(top_srcdir)/src/ddcore/misc/ \
  -I$(top_srcdir)/src/ddcore/matrix \
  -I$(top_srcdir)/src/d2k/misc \
  -I$(top_srcdir)/src/d2k/db \
  -I$(top_srcdir)/src/d2k/mechanism/ \
  -I$(top_srcdir)/src/d2k/cfg \
  -I$(top_srcdir)/src/d2k/modules/ \
  -I$(top_srcdir)/src/d2k/collision \
  -I$(top_srcdir)/src/d2k/eval \
  -I$(top_srcdir)/src/d2k/metrics \
  -I$(top_srcdir)/src/d2k/ctrl \
  -I$(top_srcdir)/src/d2k/pm

EXTRA_DIST = terrainGenerator.cxx
