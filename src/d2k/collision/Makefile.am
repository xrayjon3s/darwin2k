d2klib_LIBRARIES = libcoll.a
libcoll_a_SOURCES = \
 collision.cxx \
 obstacles.cxx \
 obsUtil.cxx \
 intersect.cxx

d2kinclude_HEADERS = collision.h intersect.h obstacles.h obsUtil.h

INCLUDES = -I$(top_srcdir)/src/ddcore/misc/ \
  -I$(top_srcdir)/src/ddcore/matrix \
  -I$(top_srcdir)/src/d2k/misc \
  -I$(top_srcdir)/src/d2k/db \
  -I$(top_srcdir)/src/d2k/cfg/ \
  -I$(top_srcdir)/src/d2k/mechanism/ \
  -I$(top_srcdir)/src/rapid/

EXTRA_DIST = cdTest.cxx
