d2klib_LIBRARIES = libctrl.a
libctrl_a_SOURCES = \
 controller.cxx \
 sriController.cxx \
 ffController.cxx \
 pidController.cxx \
 roverController.cxx \
 sri.cxx \
 solver.cxx \
 reactionForce.cxx \
 path.cxx

d2kinclude_HEADERS = solver.h \
 controller.h \
 sriController.h \
 ffController.h \
 pidController.h \
 roverController.h \
 path.h \
 reactionForce.h

noinst_HEADERS = sri.h ctrlLocal.h

INCLUDES = -I$(top_srcdir)/src/ddcore/misc/ \
  -I$(top_srcdir)/src/ddcore/matrix \
  -I$(top_srcdir)/src/d2k/misc/ \
  -I$(top_srcdir)/src/d2k/db \
  -I$(top_srcdir)/src/d2k/cfg \
  -I$(top_srcdir)/src/d2k/mechanism/ \
  -I$(top_srcdir)/src/d2k/eval \
  -I$(top_srcdir)/src/d2k/metrics \
  -I$(top_srcdir)/src/d2k/modules \
  -I$(top_srcdir)/src/d2k/pm

EXTRA_DIST = simControl.cxx simControl.h svdTest.cxx
