d2klib_LIBRARIES = libctrl.a
libctrl_a_SOURCES = \
 controller.cxx \
 pidController.cxx \
 sriController.cxx \
 ffController.cxx \
 roverController.cxx \
 roverController2.cxx \
 jointController.cxx \
 sri.cxx \
 reactionForce.cxx \
 path.cxx \
 interactivePath.cxx

d2kinclude_HEADERS = controller.h \
 sriController.h \
 ffController.h \
 pidController.h \
 roverController.h \
 roverController2.h \
 jointController.h \
 path.h \
 interactivePath.h \
 reactionForce.h

noinst_HEADERS = sri.h ctrlLocal.h

INCLUDES = -I$(top_srcdir)/src/ddcore/misc/ \
 -I$(top_srcdir)/src/ddcore/matrix \
 -I$(top_srcdir)/src/d2k/misc/ \
 -I$(top_srcdir)/src/d2k/db \
 -I$(top_srcdir)/src/d2k/cfg \
 -I$(top_srcdir)/src/dyno/mechanism/ \
 -I$(top_srcdir)/src/d2k/eval \
 -I$(top_srcdir)/src/d2k/metrics \
 -I$(top_srcdir)/src/d2k/modules \
 -I$(top_srcdir)/src/d2k/pm


