d2klib_LIBRARIES = libgen.a
d2kinclude_HEADERS = genOps.h

libgen_a_SOURCES = genOps.cxx

INCLUDES = -I$(top_srcdir)/src/ddcore/misc/ \
  -I$(top_srcdir)/src/ddcore/matrix \
  -I$(top_srcdir)/src/d2k/misc/ \
  -I$(top_srcdir)/src/d2k/db \
  -I$(top_srcdir)/src/d2k/cfg \
  -I$(top_srcdir)/src/d2k/mechanism \
  -I$(top_srcdir)/src/d2k/modules

EXTRA_DIST = genTest.cxx genTest2.cxx testModules.mdb

