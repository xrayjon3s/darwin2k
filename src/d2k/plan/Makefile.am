d2klib_LIBRARIES = libplan.a
libplan_a_SOURCES = \
	motionPlanner.cxx \
	splayTree.cxx \
	pfield.cxx

d2kinclude_HEADERS = motionPlanner.h
noinst_HEADERS = splayTree.h

INCLUDES = -I$(top_srcdir)/src/ddcore/misc/ \
  -I$(top_srcdir)/src/ddcore/matrix \
  -I$(top_srcdir)/src/d2k/misc/ \
  -I$(top_srcdir)/src/d2k/db \
  -I$(top_srcdir)/src/d2k/cfg \
  -I$(top_srcdir)/src/d2k/mechanism/ \
  -I$(top_srcdir)/src/d2k/ctrl \
  -I$(top_srcdir)/src/d2k/collision

EXTRA_DIST = computeVel.cxx mpTest.cxx oldPlanCode.cxx pftest.cxx
